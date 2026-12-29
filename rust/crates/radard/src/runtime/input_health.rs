//! Observe the SubMaster checks used by Radar::process without changing validity.
use crate::daemon::SERVICES;
use openpilot_messaging::state::State;
use std::fmt::Write;

// SubMaster receipt time is sampled after reading the ready sockets. Keep the
// publisher's timestamp separate from that local observation and from processing.
#[derive(Default, Clone, Copy)]
struct Receipt {
    source: u64,
    read: f64,
    source_gap_ms: f64,
    read_gap_ms: f64,
}

impl Receipt {
    fn observe(&mut self, source: u64, read: f64) {
        if self.source != 0 {
            self.source_gap_ms = (source as f64 - self.source as f64) * 1e-6;
            self.read_gap_ms = (read - self.read) * 1e3;
        }
        self.source = source;
        self.read = read;
    }
}

#[derive(Default)]
pub(super) struct InputHealth {
    receipts: [Receipt; SERVICES.len()],
    last: [u8; SERVICES.len()],
    ready: bool,
    window_start: f64,
    reports: u8,
    suppressed: bool,
}

impl InputHealth {
    // A cold frequency tracker is expected during startup. Only faults
    // after first healthy input qualify for errorLogMessage in the qlog.
    pub(super) fn service_fault(&self) -> bool {
        self.ready && self.last != [0; SERVICES.len()]
    }

    // One SubMaster built with exactly SERVICES, in subscription order.
    pub(super) fn observe(&mut self, state: &State, now: f64) -> Option<String> {
        let mut failed = [0; SERVICES.len()];
        for ((bits, receipt), topic) in failed
            .iter_mut()
            .zip(&mut self.receipts)
            .zip(state.topics())
        {
            if topic.updated {
                receipt.observe(topic.log_mono_time, topic.receive_time);
            }
            *bits = u8::from(!topic.ignores_alive() && !topic.alive)
                | (u8::from(topic.checks_frequency() && !topic.frequency_ok) << 1)
                | (u8::from(!topic.ignores_valid() && !topic.valid) << 2);
        }
        let ok = failed == [0; SERVICES.len()];
        self.ready |= ok;
        if self.last == failed && !self.suppressed {
            return None;
        }
        if now - self.window_start >= 1.0 {
            self.window_start = now;
            self.reports = 0;
        }
        // Avoid log floods on alternating frames, but report the final verdict.
        if self.reports >= 8 {
            self.suppressed = true;
            return None;
        }
        self.reports += 1;
        self.last = failed;
        let suppressed = std::mem::take(&mut self.suppressed);
        let mut out = format!("radard inputs mono_s={now:.6} ok={ok} suppressed={suppressed}");
        for ((bits, r), t) in failed.into_iter().zip(&self.receipts).zip(state.topics()) {
            if bits != 0 {
                let age = if t.seen {
                    (now - t.receive_time) * 1000.0
                } else {
                    -1.0
                };
                let mut separator = "";
                let _ = write!(out, " {} failed=[", t.service.name);
                for (mask, check) in [(1, "alive"), (2, "frequency"), (4, "valid")] {
                    if bits & mask != 0 {
                        out.push_str(separator);
                        out.push_str(check);
                        separator = ",";
                    }
                }
                let _ = write!(
                    out,
                    concat!(
                        "] age_ms={:.1} log_ns={} avg_hz={:.2} recent_hz={:.2}",
                        " polled={} updated={} read_s={:.6} source_gap_ms={:.2} read_gap_ms={:.2}"
                    ),
                    age,
                    t.log_mono_time,
                    t.tracker.average.average().recip(),
                    t.tracker.recent.average().recip(),
                    t.polled,
                    t.updated,
                    t.receive_time,
                    r.source_gap_ms,
                    r.read_gap_ms,
                );
            }
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_messaging::state::Mirror;

    fn sample(bad_tracks: bool, stale_car: bool) -> State {
        let mut state = State::new(&SERVICES, crate::daemon::options()).unwrap();
        state
            .mirror(&SERVICES.map(|name| Mirror {
                name,
                event: None,
                valid: name != "livePose" && !(name == "liveTracks" && bad_tracks),
                alive: name != "livePose" && !(name == "carState" && stale_car),
                receive_time: 9.9,
                log_mono_time: 123,
            }))
            .unwrap();
        state
    }

    #[test]
    fn track_receipt_is_distinct_from_publish_and_model_processing() {
        let mut state = State::new(&SERVICES, crate::daemon::options()).unwrap();
        let mut h = InputHealth::default();
        let mut message = String::new();
        for (stamp, read, valid) in [(8_900_000_000, 8.95, true), (8_950_000_000, 9.05, false)] {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<openpilot_cereal::log_capnp::event::Builder>();
            root.set_log_mono_time(stamp);
            root.set_valid(valid);
            root.init_live_tracks();
            state
                .update(read, &[capnp::serialize::write_message_to_words(&m)])
                .unwrap();
            message = h.observe(&state, read + 0.003).unwrap();
        }
        assert!(message.contains("age_ms=3.0 log_ns=8950000000"));
        assert!(message.contains("read_s=9.050000 source_gap_ms=50.00 read_gap_ms=100.00"));
        assert!(!state.all_checks(&SERVICES).unwrap());
    }

    #[test]
    fn actual_checks_ignore_pose_and_report_changes_once() {
        let mut h = InputHealth::default();
        assert!(h.observe(&sample(true, true), 9.).is_some());
        assert!(!h.service_fault());
        let good = sample(false, false);
        assert!(h.observe(&good, 9.5).is_some());
        assert!(!h.service_fault());
        assert!(good.all_checks(&SERVICES).unwrap());
        assert!(h.observe(&good, 10.).is_none());
        let bad = sample(true, true);
        assert!(!bad.all_checks(&SERVICES).unwrap());
        let message = h.observe(&bad, 10.1).unwrap();
        assert!(h.service_fault());
        assert!(message.contains("carState failed=[alive,frequency"));
        assert!(message.contains("liveTracks failed=[valid]"));
        assert!(message.contains("log_ns=123"));
        assert!(!message.contains("livePose"));
        assert!(h.observe(&bad, 10.2).is_none());
        assert!(!h
            .observe(&sample(true, false), 10.3)
            .unwrap()
            .contains("carState"));
        assert!(h.observe(&good, 10.4).unwrap().contains("ok=true"));
        assert!(!h.service_fault());
        assert!(h.observe(&good, 10.5).is_none());
    }

    #[test]
    fn a_slow_but_fresh_model_is_a_frequency_failure() {
        use openpilot_cereal::log_capnp::event;
        let mut opts = crate::daemon::options();
        for name in ["carState", "liveTracks"] {
            opts.ignore_alive.push(name.into());
            opts.ignore_valid.push(name.into());
        }
        let mut state = State::new(&SERVICES, opts).unwrap();
        let mut b = capnp::message::Builder::new_default();
        let mut event = b.init_root::<event::Builder>();
        event.set_valid(true);
        event.init_model_v2();
        let input = [capnp::serialize::write_message_to_words(&b)];
        state.update(10., &input).unwrap();
        state.update(10.1, &input).unwrap();
        assert!(state.all_alive(&SERVICES).unwrap());
        assert!(state.all_valid(&SERVICES).unwrap());
        assert!(!state.all_frequency_ok(&SERVICES).unwrap());
        let message = InputHealth::default().observe(&state, 10.11).unwrap();
        assert!(message.contains("modelV2 failed=[frequency] age_ms=10.0"));
        assert!(message.contains("avg_hz=10.00"));
        assert!(!message.contains("liveTracks"));
    }

    #[test]
    fn bounded_flapping_still_reports_recovery() {
        let mut h = InputHealth::default();
        for i in 0..20 {
            assert_eq!(
                h.observe(&sample(i % 2 == 0, false), 10. + f64::from(i) * 0.04)
                    .is_some(),
                i < 8
            );
        }
        assert!(h
            .observe(&sample(false, false), 11.)
            .unwrap()
            .contains("ok=true suppressed=true"));
    }
}
