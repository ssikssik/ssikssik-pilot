//! Per-tick comparison only. Counters, checksums and time fields are part of
//! the wire image. Never mask them, or move a message into an adjacent tick.
use super::{Frame, Result};
use openpilot_can::dbc::Dbc;
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Default, Serialize)]
pub(super) struct CanAudit {
    pub ticks: usize,
    pub different_ticks: usize,
    pub reordered_ticks: usize,
    pub first_tick: Option<usize>,
    by_bus_address: BTreeMap<String, Message>,
}

#[derive(Default, Serialize)]
struct Message {
    paired: usize,
    missing: usize,
    extra: usize,
    length_diff: usize,
    data_diff: usize,
    signals: BTreeMap<String, usize>,
    // Exactly one group per payload difference, including checksum changes.
    // Individual DBC signal counts above can overlap within the same frame.
    signal_sets: BTreeMap<String, Timing>,
    paired_timing: Timing,
    byte_offsets: BTreeMap<usize, usize>,
    first_tick: Option<usize>,
}

/// Publications observed between CAN reception and carOutput. This is a
/// window, not a claim that card received any particular publication.
#[derive(Clone, Copy, Default)]
pub(super) struct Window {
    pub received: u64,
    pub output: u64,
    pub latest: [u64; 3],
    pub legacy: bool,
    pub applied: bool,
    pub reused: bool,
}

#[derive(Default, Serialize)]
struct Timing {
    frames: usize,
    missing_window: usize,
    control: usize,
    model: usize,
    radar: usize,
    legacy: usize,
    missing_apply: usize,
    reused: usize,
}

impl Timing {
    fn record(&mut self, window: Window) {
        self.frames += 1;
        self.legacy += usize::from(window.legacy);
        self.missing_apply += usize::from(!window.applied);
        self.reused += usize::from(window.reused);
        if window.received == 0 || window.received > window.output {
            self.missing_window += 1;
            return;
        }
        let [control, model, radar] = window
            .latest
            .map(|stamp| usize::from(window.received < stamp && stamp <= window.output));
        self.control += control;
        self.model += model;
        self.radar += radar;
    }
}

impl CanAudit {
    fn message(&mut self, f: &Frame) -> &mut Message {
        self.by_bus_address
            .entry(format!("{}:0x{:X}", f.bus, f.address))
            .or_default()
    }

    #[cfg(test)]
    fn compare(&mut self, expected: &[Frame], actual: &[Frame], dbc: &Dbc) -> Result<()> {
        self.compare_window(expected, actual, dbc, Window::default())
    }

    pub fn compare_window(
        &mut self,
        expected: &[Frame],
        actual: &[Frame],
        dbc: &Dbc,
        window: Window,
    ) -> Result<()> {
        self.ticks += 1;
        let tick = self.ticks;
        let mut used = vec![false; actual.len()];
        let mut highest = None;
        let mut reordered = false;
        let mut different = false;
        for frame in expected {
            let counts = self.message(frame);
            // Pair repeated identifiers in their occurrence order. Inserting
            // a different message must not shift every following comparison.
            let Some((index, generated)) = actual
                .iter()
                .enumerate()
                .find(|(i, g)| !used[*i] && frame.bus == g.bus && frame.address == g.address)
            else {
                counts.missing += 1;
                counts.first_tick.get_or_insert(tick);
                different = true;
                continue;
            };
            used[index] = true;
            reordered |= highest.is_some_and(|n| n > index);
            highest = highest.max(Some(index));
            counts.paired += 1;
            counts.paired_timing.record(window);
            if frame.data != generated.data {
                different = true;
                counts.first_tick.get_or_insert(tick);
                if frame.data.len() != generated.data.len() {
                    counts.length_diff += 1;
                }
                let mut mismatch = false;
                for (i, (left, right)) in frame.data.iter().zip(&generated.data).enumerate() {
                    if left != right {
                        *counts.byte_offsets.entry(i).or_default() += 1;
                        mismatch = true;
                    }
                }
                counts.data_diff += usize::from(mismatch);
                let mut changed = Vec::new();
                // The byte audit above still covers unknown/reserved fields
                // and frames without a matching DBC layout.
                if let Some(message) = dbc
                    .messages
                    .get(&frame.address)
                    .filter(|m| m.size == frame.data.len() && m.size == generated.data.len())
                {
                    for signal in &message.signals {
                        if signal.raw(&frame.data)? != signal.raw(&generated.data)? {
                            *counts.signals.entry(signal.name.clone()).or_default() += 1;
                            changed.push(signal.name.as_str());
                        }
                    }
                }
                if mismatch {
                    changed.sort_unstable();
                    let key = if changed.is_empty() {
                        "<unmapped>".to_owned()
                    } else {
                        changed.join("+")
                    };
                    counts.signal_sets.entry(key).or_default().record(window);
                }
            }
        }
        for (f, paired) in actual.iter().zip(used) {
            if !paired {
                let counts = self.message(f);
                counts.extra += 1;
                counts.first_tick.get_or_insert(tick);
                different = true;
            }
        }
        self.reordered_ticks += usize::from(reordered);
        if reordered || different {
            self.first_tick.get_or_insert(tick);
            self.different_ticks += 1;
        }
        Ok(())
    }
}

// Publication times are unique per topic. Subscriber receipts may repeat, but
// must be monotonic even when the older frame still exists in history.
#[derive(Default)]
pub(super) struct Clocks {
    topics: BTreeMap<&'static str, u64>,
    card: [u64; 3],
}
impl Clocks {
    pub fn publish(&mut self, name: &'static str, time: u64) -> Result<()> {
        if time == 0
            || self
                .topics
                .insert(name, time)
                .is_some_and(|last| time <= last)
        {
            return Err(format!("missing, duplicate or reversed {name} time").into());
        }
        Ok(())
    }

    pub fn poll(&mut self, out: u64, samples: [u64; 3]) -> Result<()> {
        if samples
            .iter()
            .zip(self.card)
            .any(|(&t, prev)| t > out || t < prev)
        {
            return Err("reversed or future card receipt".into());
        }
        self.card = samples;
        Ok(())
    }
}

#[derive(Default, Serialize)]
pub(super) struct Differences {
    samples: usize,
    pub different: usize,
    first_tick: Option<usize>,
    peak: f64,
}
impl Differences {
    pub fn record(&mut self, tick: usize, delta: f64) {
        self.samples += 1;
        if delta != 0. {
            self.different += 1;
            self.first_tick.get_or_insert(tick);
            self.peak = self.peak.max(delta.abs());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn count_unmasked_fields_and_order_without_cross_tick_alignment() {
        let a = Frame {
            bus: 0,
            address: 1,
            data: vec![1, 2, 3],
        };
        let b = Frame {
            bus: 2,
            ..a.clone()
        };
        let c = Frame {
            address: 2,
            ..a.clone()
        };
        let mut wire = CanAudit::default();
        let dbc = Dbc::parse(
            "fixture",
            r#"BO_ 1 Sample: 3 XXX
 SG_ COUNTER : 0|8@1+ (1,0) [0|255] "" XXX
 SG_ VALUE : 8|8@1+ (1,0) [0|255] "" XXX"#,
        )
        .unwrap();
        wire.compare(&[a.clone(), b.clone()], &[a.clone(), b.clone()], &dbc)
            .unwrap();
        wire.compare(&[a.clone(), b.clone()], &[b.clone(), a.clone()], &dbc)
            .unwrap();
        wire.compare(&[a.clone(), b.clone()], &[c.clone(), a.clone()], &dbc)
            .unwrap();
        wire.compare(&[c.clone()], &[b.clone()], &dbc).unwrap();
        wire.compare(
            &[a.clone(), a.clone()],
            &[
                a.clone(),
                Frame {
                    data: vec![5, 2],
                    ..a.clone()
                },
            ],
            &dbc,
        )
        .unwrap();
        assert_eq!(wire.first_tick, Some(2));
        assert_eq!(wire.different_ticks, 4);
        assert_eq!(wire.reordered_ticks, 1);
        assert_eq!(wire.message(&b).extra, 1);
        assert_eq!(wire.message(&b).missing, 1);
        assert_eq!(wire.message(&c).missing, 1);
        let m = wire.message(&a);
        assert_eq!((m.paired, m.length_diff, m.data_diff), (5, 1, 1));
        assert_eq!(m.byte_offsets, BTreeMap::from([(0, 1)]));
        assert_eq!(m.first_tick, Some(5));
        wire.compare(
            &[a.clone()],
            &[Frame {
                data: vec![2, 2, 3],
                ..a.clone()
            }],
            &dbc,
        )
        .unwrap();
        assert_eq!(
            wire.message(&a).signals,
            BTreeMap::from([("COUNTER".to_string(), 1)])
        );
    }

    #[test]
    fn count_each_frame_once_even_with_checksum_and_multiple_signal_changes() {
        let dbc = Dbc::parse(
            "fixture",
            r#"BO_ 1 Sample: 3 XXX
 SG_ CHECKSUM : 0|8@1+ (1,0) [0|255] "" XXX
 SG_ VALUE : 8|8@1+ (1,0) [0|255] "" XXX"#,
        )
        .unwrap();
        let a = Frame {
            bus: 0,
            address: 1,
            data: vec![0, 0, 0],
        };
        let mut wire = CanAudit::default();
        for (received, data) in [
            (10, vec![1, 2, 0]),
            (0, vec![1, 2, 0]),
            (10, vec![0, 0, 1]),
            (10, vec![0, 0, 0]),
        ] {
            let window = Window {
                received,
                output: 20,
                latest: [10, 20, 21],
                legacy: true,
                ..Default::default()
            };
            wire.compare_window(
                std::slice::from_ref(&a),
                &[Frame { data, ..a.clone() }],
                &dbc,
                window,
            )
            .unwrap();
        }
        let m = wire.message(&a);
        assert_eq!((m.paired, m.data_diff), (4, 3));
        assert_eq!(m.paired_timing.model, 3);
        assert_eq!(m.signal_sets["<unmapped>"].frames, 1);
        let pair = &m.signal_sets["CHECKSUM+VALUE"];
        assert_eq!((pair.frames, pair.missing_window), (2, 1));
        assert_eq!((pair.control, pair.model, pair.radar), (0, 1, 0));
        assert_eq!((pair.legacy, pair.missing_apply), (2, 2));
    }

    #[test]
    fn ev4_recovery_preserves_fractional_cap_until_wire_rounding() {
        use openpilot_can::packer::Packer;
        use openpilot_card::brands::hyundai::authority::{AngleAuthority, AuthorityInput};
        let dbc = Dbc::parse(
            "fixture",
            r#"BO_ 203 LFA_ALT: 24 XXX
 SG_ LKAS_ANGLE_MAX_TORQUE : 55|8@0+ (1,0) [0|255] "" XXX"#,
        )
        .unwrap();
        let mut packer = Packer::new(dbc.into());
        let mut authority = AngleAuthority {
            max_torque: 250.,
            ..Default::default()
        };
        let mut input = AuthorityInput {
            active: true,
            pressed: true,
            torque: 0.,
            threshold: 250.,
            y_std: Some(0.1),
            request: 0.,
        };
        assert_eq!(authority.update(input).unwrap(), 230.);
        input.pressed = false;
        for _ in 0..19 {
            assert_eq!(authority.update(input).unwrap(), 230.);
        }
        // Python CANPacker uses floor(value + 0.5), including a tie
        // following 20 low-torque frames. Integer truncation gives 234.
        for (cap, byte) in [
            (234.5, 235),
            (239., 239),
            (243.5, 244),
            (248., 248),
            (250., 250),
        ] {
            let value = authority.update(input).unwrap();
            assert_eq!(value, cap);
            let payload = packer
                .pack("LFA_ALT", &[("LKAS_ANGLE_MAX_TORQUE", value)], None)
                .unwrap();
            assert_eq!(crate::angle(&payload).unwrap().2, byte);
        }
        assert!(!authority.recovering);
    }

    #[test]
    fn allow_repeated_receipts_but_not_repeated_frames_or_clock_reversal() {
        let mut stamps = Clocks::default();
        stamps.publish("carControl", 10).unwrap();
        stamps.publish("carOutput", 10).unwrap();
        assert!(stamps.publish("carControl", 10).is_err());
        assert!(stamps.publish("sendcan", 0).is_err());
        stamps.poll(11, [10, 8, 9]).unwrap();
        stamps.poll(12, [10, 8, 9]).unwrap();
        assert!(stamps.poll(13, [10, 7, 9]).is_err());
        assert!(stamps.poll(13, [10, 8, 14]).is_err());
    }
}

// Control ticks and card apply ticks have different clocks. Classify command
// differences before application, and torque differences only at application.
// Groups overlap. Eligibility flags are context, not proof a feature fired.
#[derive(Default, Serialize)]
pub(super) struct ControlAudit {
    pub command_angle: Differences,
    pub command_accel: Differences,
    pub command_target: Differences,
    pub authority: Differences,
    angle_deg: BTreeMap<&'static str, Differences>,
    accel_mps2: BTreeMap<&'static str, Differences>,
    torque_byte: BTreeMap<&'static str, Differences>,
    #[serde(skip)]
    prior: Option<[bool; 4]>,
    #[serde(skip)]
    pressed: bool,
}
impl ControlAudit {
    pub fn command(
        &mut self,
        tick: usize,
        input: &openpilot_controlsd::inputs::Inputs,
        manual: bool,
        actual: super::car_control::actuators::Reader<'_>,
        reference: super::car_control::actuators::Reader<'_>,
    ) -> Result<()> {
        let delta = f64::from(actual.get_accel() - reference.get_accel());
        let angle = f64::from(actual.get_steering_angle_deg() - reference.get_steering_angle_deg());
        let target = f64::from(actual.get_a_target() - reference.get_a_target());
        if ![angle, delta, target].iter().all(|v| v.is_finite()) {
            return Err("non-finite controller comparison".into());
        }
        self.command_angle.record(tick, angle);
        self.command_accel.record(tick, delta);
        self.command_target.record(tick, target);
        let cs = &input.car;
        let lanes = input.model.confident_lanes;
        let now = [lanes, cs.standstill, cs.cruise_enabled, cs.paddle_pause];
        let [had_lanes, stopped, acc, paddle] = self.prior.replace(now).unwrap_or(now);
        for (context, selected) in [
            (
                "curve_clear_80_130",
                input.curve_clear && (80.0..=130.).contains(&(cs.speed * 3.6)),
            ),
            ("lanes_lost", had_lanes && !lanes),
            ("lanes_restored", !had_lanes && lanes),
            ("narrow_clear", input.narrow_clear),
            ("manual_ratio", manual),
            ("learned_ratio", !manual),
        ] {
            if selected {
                self.angle_deg
                    .entry(context)
                    .or_default()
                    .record(tick, angle);
            }
        }
        use super::car_control::actuators::LongControlState as L;
        let state = actual.get_long_control_state()?;
        for (context, selected) in [
            ("off", state == L::Off),
            ("pid", state == L::Pid),
            ("stopping", state == L::Stopping),
            ("starting", state == L::Starting),
            (
                "state_changed",
                state != reference.get_long_control_state()?,
            ),
            ("target_changed", target != 0.),
            ("standstill", cs.standstill),
            ("restart", stopped && !cs.standstill),
            ("acc_release", acc && !cs.cruise_enabled),
            ("paddle_held", cs.paddle_pause),
            ("paddle_release", paddle && !cs.paddle_pause),
        ] {
            if selected {
                self.accel_mps2
                    .entry(context)
                    .or_default()
                    .record(tick, delta);
            }
        }
        Ok(())
    }
    pub fn torque(
        &mut self,
        tick: usize,
        pressed: bool,
        recovering: bool,
        reused: bool,
        stamped: bool,
        delta: i16,
    ) {
        for (context, selected) in [
            ("driver", pressed),
            ("release", self.pressed && !pressed),
            ("recovering", !pressed && recovering),
            ("ordinary", !pressed && !recovering),
            ("reused", reused),
            ("new", !reused),
            ("stamped", stamped),
            ("estimated", !stamped),
        ] {
            if selected {
                self.torque_byte
                    .entry(context)
                    .or_default()
                    .record(tick, f64::from(delta));
            }
        }
        self.pressed = pressed;
    }
}
