use super::{input, publication, readiness, ApplyInput, Card, Error, StateTail, StepIo, Vehicle};
use crate::{can_wire, toggle::Button, xiaoge};
use openpilot_cereal::car_capnp::{car_params, car_state};

// pandad stamps in BOOTTIME, card receives/applies in MONOTONIC. Never
// measure age across those clocks or assume a queued packet is current.
fn park_can_time(
    state: car_state::Reader<'_>,
    previous: car_state::Reader<'_>,
    apply_ns: u64,
    can_now_ns: u64,
) -> Option<u64> {
    let packet = state.get_radar_input().ok()?;
    let last = previous.get_radar_input().ok()?;
    let stamp = packet.get_last_can_mono_time();
    let received = packet.get_receive_mono_time();
    (packet.get_can_packet_count() == 1
        && packet.get_first_can_mono_time() == stamp
        && last.get_last_can_mono_time() > 0
        && last.get_receive_mono_time() > 0
        && (1..=40_000_000).contains(&stamp.checked_sub(last.get_last_can_mono_time())?)
        && (1..=40_000_000).contains(&received.checked_sub(last.get_receive_mono_time())?)
        && apply_ns.checked_sub(received)? <= 40_000_000
        && can_now_ns.checked_sub(stamp)? <= 40_000_000)
        .then_some(can_now_ns)
}

impl Card {
    pub fn step(
        &mut self,
        vehicle: &mut impl Vehicle,
        tail: &mut impl StateTail,
        io: &mut impl StepIo,
    ) -> Result<(), Error> {
        let cpu_start = io.thread_cpu_ns();
        let raw = io.receive_can_raw()?;
        let receive = io.monotonic_ns();
        self.diagnostics.receive(receive, raw.is_empty());
        let packets = raw
            .iter()
            .map(|bytes| can_wire::decode(bytes))
            .collect::<Result<Vec<_>, _>>()?;
        let decoded = io.monotonic_ns();
        vehicle.set_speedcam_context(
            input::control(io.subscribers())?.get_enabled(),
            tail.cruise_speed_kph(),
        );
        let mut message = vehicle.update(&packets, decoded)?;
        vehicle.emit_diagnostics(io)?;
        let updated = io.monotonic_ns();
        io.update_subscribers()?;
        let subscribed = io.monotonic_ns();
        if let Some(bytes) = input::vision_bytes(io.subscribers())? {
            match xiaoge::parse(bytes) {
                Ok(result) => self.vision = Some(result),
                Err(error) => {
                    self.vision = None;
                    if subscribed.saturating_sub(self.vision_error_at) >= 5_000_000_000 {
                        io.warning(&format!("invalid Xiaoge vision payload: {error}"))?;
                        self.vision_error_at = subscribed;
                    }
                }
            }
        }
        let mut state = message.get_root::<car_state::Builder>()?;
        // carrot card.py: canError alert text2 names the timed-out messages
        // (at most two, one line).
        let can_result = if state.reborrow_as_reader().get_can_valid() {
            String::new()
        } else {
            vehicle
                .invalid_can_messages()
                .into_iter()
                .take(2)
                .collect::<Vec<_>>()
                .join(", ")
        };
        if can_result != self.can_parser_result {
            io.put_nonblocking("CanParserResult", can_result.as_bytes())?;
            self.can_parser_result = can_result;
        }
        self.vision_sources =
            xiaoge::record_sources(state.reborrow(), self.vision.as_ref(), subscribed);
        xiaoge::apply(state.reborrow(), self.vision.as_ref(), subscribed);
        if raw.is_empty() {
            self.can_timeouts = self.can_timeouts.checked_add(1).ok_or(Error::Numeric)?;
        }
        if self.replay && !raw.is_empty() {
            self.replay_time = packets.first().map(|packet| packet.mono_time);
        }
        let mut radar = state.reborrow().init_radar_input();
        radar.set_first_can_mono_time(packets.first().map_or(0, |packet| packet.mono_time));
        radar.set_last_can_mono_time(packets.last().map_or(0, |packet| packet.mono_time));
        radar.set_can_packet_count(u32::try_from(packets.len())?);
        radar.set_receive_mono_time(if self.replay && !raw.is_empty() {
            self.replay_time.ok_or(Error::ReplayTimestamp)?
        } else {
            receive
        });
        let vision_done = io.monotonic_ns();
        if let Some(flags) = io.settings_flags() {
            self.metric = flags.metric;
            self.experimental = flags.experimental;
        } else if self
            .settings_updated
            .is_none_or(|previous| subscribed.saturating_sub(previous) >= 100_000_000)
        {
            self.metric = self.settings.get_bool("IsMetric")?;
            self.experimental = self.settings.get_bool("ExperimentalMode")?
                && self
                    .params
                    .get_root_as_reader::<car_params::Reader>()?
                    .get_openpilot_longitudinal_control();
            self.settings_updated = Some(subscribed);
        }
        let tail_now = io.now();
        tail.set_speedcam_gas_tok_consumed(vehicle.speedcam_gas_tok_consumed());
        tail.set_stock_adopt_kph(vehicle.stock_adopt_kph());
        tail.update(state.reborrow(), io.subscribers(), self.metric, tail_now)?;
        for (key, bytes) in tail.take_param_writes() {
            io.put_nonblocking(&key, &bytes)?;
        }
        for line in tail.take_prints() {
            io.print(&line)?;
        }
        if input::control(io.subscribers())?.get_enabled() && !self.previous_enabled {
            if let Some(flags) = io.settings_flags() {
                self.experimental = flags.experimental;
            }
            tail.initialize(
                self.previous_state
                    .get_root_as_reader::<car_state::Reader>()?,
                self.experimental,
            )?;
        }
        tail.project(state.reborrow())?;
        vehicle.set_soft_hold(state.reborrow_as_reader().get_soft_hold_active());
        vehicle.commit_state(state.reborrow_as_reader())?;
        let state_done = io.monotonic_ns();
        for (index, start, end) in [
            (0, receive, decoded),
            (1, decoded, updated),
            (2, updated, subscribed),
            (3, subscribed, vision_done),
            (4, vision_done, state_done),
            (5, receive, state_done),
        ] {
            self.diagnostics.stage(index, start, end);
        }
        let buttons = state
            .reborrow_as_reader()
            .get_button_events()?
            .iter()
            .map(|button| {
                Ok(Button {
                    kind: button.get_type()? as u16,
                    pressed: button.get_pressed(),
                })
            })
            .collect::<Result<Vec<_>, capnp::NotInSchema>>()?;
        if self.toggle.update(
            &buttons,
            (input::control(io.subscribers())?.get_enabled(), io.now()),
        ) {
            if self.has_controller
                && !self
                    .params
                    .get_root_as_reader::<car_params::Reader>()?
                    .get_dashcam_only()
            {
                let enabled = !self.settings.get_bool("OpenpilotEnabledToggle")?;
                let enabled_text = if enabled { "True" } else { "False" };
                io.warning(&format!(
                    "Cruise MAIN long press: setting OpenpilotEnabledToggle to {enabled_text}"
                ))?;
                self.settings.put_bool("OpenpilotEnabledToggle", enabled)?;
                self.settings.put_bool("OnroadCycleRequested", true)?;
            } else {
                io.warning("Cruise MAIN long press ignored: vehicle has no openpilot controller")?;
            }
        }
        let publish_start = io.monotonic_ns();
        publication::publish(self, state.into_reader(), io)?;
        let published = io.monotonic_ns();
        self.diagnostics.stage(6, publish_start, published);
        let initialized = input::initialized(io.subscribers())?;
        if initialized && !self.initialized_previous {
            self.diagnostics.reset_pre_init();
        }
        if !self
            .params
            .get_root_as_reader::<car_params::Reader>()?
            .get_passive()
            && initialized
        {
            if !self.initialized_previous {
                vehicle.init(io)?;
                for (key, bytes) in vehicle.take_param_writes() {
                    io.put_nonblocking(&key, &bytes)?;
                }
                vehicle.emit_diagnostics(io)?;
                io.put_nonblocking("ControlsReady", b"1")?;
            }
            if io.subscribers().all_alive(&["carControl"])? {
                let apply_start = io.monotonic_ns();
                let monotonic_ns = apply_start;
                let now_ns = if self.replay {
                    self.replay_time.ok_or(Error::ReplayTimestamp)?
                } else {
                    publication::event_time(io)?
                };
                let reboot = self.settings.get_bool("ImpactDashcamReboot")?;
                let (lateral_ready, mut guarded) = readiness::guard(
                    &mut self.lateral_startup,
                    io.subscribers(),
                    message.get_root_as_reader::<car_state::Reader>()?,
                )?;
                if reboot {
                    guarded = Some(readiness::reboot(
                        input::control(io.subscribers())?,
                        message.get_root_as_reader::<car_state::Reader>()?,
                    )?);
                }
                let candidate = match &guarded {
                    Some(message) => message.get_root_as_reader()?,
                    None => input::control(io.subscribers())?,
                };
                let voice_backed = {
                    let id = candidate.get_assistant_lane_signal_id()?.to_str()?;
                    id.is_empty() || {
                        let seconds = monotonic_ns as f64 * 1e-9;
                        let subs = io.subscribers();
                        let fresh = ["carControl", "modelV2"].iter().all(|name| {
                            subs.topic(name).is_ok_and(|t| {
                                t.alive
                                    && t.valid
                                    && (0. ..0.2).contains(&(seconds - t.receive_time))
                            })
                        });
                        let meta = input::model(subs)?.and_then(|m| m.get_meta().ok());
                        candidate.get_lat_active()
                            && fresh
                            && meta.is_some_and(|m| {
                                m.get_assistant_lane_signal_route()
                                    .ok()
                                    .and_then(|t| t.to_str().ok())
                                    == Some("native")
                                    && m.get_assistant_lane_signal_id()
                                        .ok()
                                        .and_then(|t| t.to_str().ok())
                                        == Some(id)
                            })
                    }
                };
                let cancelled = readiness::cancelled_voice_blinkers(
                    candidate,
                    message.get_root_as_reader::<car_state::Reader>()?,
                    voice_backed,
                )?;
                if cancelled.is_some() {
                    guarded = cancelled;
                }
                let control = if let Some(message) = &guarded {
                    message
                        .get_root_as_reader::<openpilot_cereal::car_capnp::car_control::Reader>()?
                } else {
                    input::control(io.subscribers())?
                };
                let applied_enabled = control.get_enabled();
                let applied_control = if self.native_voice.is_some() {
                    let mut copy = super::Message::new_default();
                    copy.set_root(control)?;
                    Some(copy)
                } else {
                    None
                };
                let state = message.get_root_as_reader::<car_state::Reader>()?;
                let park_can_ns = if state.get_standstill()
                    && matches!(state.get_gear_shifter(), Ok(car_state::GearShifter::Park))
                {
                    // Replay retains first-packet time, never a live clock.
                    let can_now = if self.replay {
                        Some(now_ns)
                    } else {
                        io.can_boottime_ns()
                    };
                    let previous = self
                        .previous_state
                        .get_root_as_reader::<car_state::Reader>()?;
                    can_now.and_then(|now| park_can_time(state, previous, now_ns, now))
                } else {
                    None
                };
                let result = vehicle.apply(ApplyInput {
                    control,
                    now_ns,
                    park_can_ns,
                    subscribers: Some(io.subscribers()),
                    initialized: self.initialized_previous,
                    lateral_ready,
                    impact_reboot: reboot,
                    vision: self.vision.as_ref(),
                    monotonic_ns,
                    model: input::model(io.subscribers())?,
                    radar: input::radar(io.subscribers())?,
                });
                // Keep the clock and actuator result together even if a later
                // parameter write or diagnostic publication fails.
                let result = result.map(|output| {
                    self.last_actuators = output.actuators;
                    self.previous_apply_ns = now_ns;
                    output.can
                });
                for (key, bytes) in vehicle.take_param_writes() {
                    io.put_nonblocking(&key, &bytes)?;
                }
                let can = result?;
                vehicle.emit_diagnostics(io)?;
                let applied = io.monotonic_ns();
                let state = message.get_root_as_reader::<car_state::Reader>()?;
                let bytes = can_wire::encode_sendcan(
                    &can,
                    state.get_can_valid(),
                    publication::event_time(io)?,
                    now_ns,
                )?;
                io.publish("sendcan", &bytes)?;
                let sent = io.monotonic_ns();
                if let (Some(voice), Some(copy)) = (&mut self.native_voice, &applied_control) {
                    voice.update(
                        sent as f64 * 1e-9,
                        copy.get_root_as_reader::<openpilot_cereal::car_capnp::car_control::Reader>()?,
                        state,
                        vehicle.raw_blinkers(),
                        &can,
                    );
                }
                self.diagnostics.stage(7, apply_start, applied);
                self.diagnostics.stage(8, applied, sent);
                self.diagnostics.stage(9, receive, sent);
                for line in self.diagnostics.applied() {
                    io.warning(&line)?;
                }
                self.previous_enabled = applied_enabled;
            }
        }
        self.initialized_previous = initialized;
        self.previous_state = message;
        let end = io.monotonic_ns();
        let cpu_end = io.thread_cpu_ns();
        io.diagnostics(&self.diagnostics.values(end, cpu_start, cpu_end)?)?;
        Ok(())
    }
}

#[cfg(test)]
mod park_clock_tests {
    use super::{car_state, park_can_time};
    use capnp::message::Builder;

    fn check(
        stamp: u64,
        received: u64,
        count: u32,
        previous: (u64, u64),
        apply: u64,
        can_now: u64,
    ) -> Option<u64> {
        let mut current = Builder::new_default();
        let mut cs = current.init_root::<car_state::Builder>();
        let mut packet = cs.reborrow().init_radar_input();
        packet.set_first_can_mono_time(stamp);
        packet.set_last_can_mono_time(stamp);
        packet.set_can_packet_count(count);
        packet.set_receive_mono_time(received);
        let mut last = Builder::new_default();
        let mut cs_last = last.init_root::<car_state::Builder>();
        let mut prior = cs_last.reborrow().init_radar_input();
        prior.set_last_can_mono_time(previous.0);
        prior.set_receive_mono_time(previous.1);
        park_can_time(cs.into_reader(), cs_last.into_reader(), apply, can_now)
    }

    #[test]
    fn ev4_park_clock_separates_suspend_from_staleness() {
        let apply = 1_000_000_000;
        for offset in [0, 15_000_000, 36_000_000_000_000] {
            let boot = apply + offset;
            let prior = (boot - 10_000_000, apply - 10_000_000);
            assert_eq!(
                check(boot - 2_000_000, apply - 1_000_000, 1, prior, apply, boot),
                Some(boot)
            );
            assert_eq!(
                check(boot, apply, 1, prior, apply + 40_000_000, boot + 40_000_000),
                Some(boot + 40_000_000)
            );
            assert_eq!(check(boot, apply, 1, prior, apply - 1, boot), None);
            assert_eq!(check(boot, apply, 1, prior, apply, boot - 1), None);
            assert_eq!(check(boot, apply, 1, prior, apply + 40_000_001, boot), None);
            assert_eq!(check(boot, apply, 1, prior, apply, boot + 40_000_001), None);
        }
    }

    #[test]
    fn ev4_park_clock_rejects_backlog_and_stalled_or_discontinuous_replay() {
        let t = 1_000_000_000;
        let prior = (t - 10_000_000, t - 10_000_000);
        assert_eq!(check(t, t, 1, prior, t, t), Some(t));
        for count in [0, 2] {
            assert_eq!(check(t, t, count, prior, t, t), None);
        }
        for bad in [0, t - 40_000_001, t, t + 1] {
            assert_eq!(check(t, t, 1, (bad, prior.1), t, t), None);
            assert_eq!(check(t, t, 1, (prior.0, bad), t, t), None);
        }
    }
}
