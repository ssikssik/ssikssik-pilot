//! Extra blind-spot evidence only. Do not feed GV80 corner objects into lead selection.
//!
//! Ported from `opendbc/car/hyundai/gv80_radar.py` (`72f33502ee` / `origin/main`).

use openpilot_can::{dbc::Dbc, parser::Parser};
use openpilot_cereal::car_capnp::car_state;
use std::{collections::BTreeMap, path::Path, sync::Arc};

/// DBC file name next to `hyundai_canfd_generated.dbc`.
pub const CORNER_OBJECT_241_DBC: &str = "hyundai_canfd_corner_radar_241_generated.dbc";

// 20 Hz nominal. A missed report breaks confirmation, even if another slot is alive.
const MIN_INTERVAL_NS: u64 = 25_000_000;
const MAX_AGE_NS: u64 = 80_000_000;
const HOLD_NS: u64 = 600_000_000;
const CONFIRM_REPORTS: u8 = 3;
const POLL_NS: u64 = 10_000_000; // round(DT_CTRL * 1e9)
const RIGHT_BANK_START: u32 = 0x279;

pub fn addrs() -> impl Iterator<Item = u32> {
    (0x241..0x250).chain(0x279..0x288)
}

/// Optional side-object decoder on ACAN (`radar_interface.py:get_corner_object_241_can_parser`).
/// Never makes CAN validity depend on it (`frequency = NaN`, `enforce_size = true`).
pub fn open_parser(
    base_dbc_path: &Path,
    acan_bus: u8,
    now_ns: u64,
) -> Result<Option<Parser>, openpilot_can::Error> {
    let dbc_path = base_dbc_path.with_file_name(CORNER_OBJECT_241_DBC);
    if !dbc_path.is_file() {
        return Ok(None);
    }
    let dbc = Arc::new(Dbc::load(&dbc_path)?);
    let mut parser = Parser::new(dbc, acan_bus, now_ns);
    for addr in addrs() {
        parser.add_address(addr, Some(f64::NAN), false, now_ns)?;
    }
    // The same IDs occur in the 32-byte 0x235 radar and in unrelated EV4 messages.
    parser.set_enforce_size(true);
    Ok(Some(parser))
}

#[derive(Clone, Debug)]
struct Slot {
    timestamp: u64,
    object_id: u32,
    x: f64,
    y: f64,
    speed: f64,
    near: bool,
    approach_count: u8,
}

impl Slot {
    fn left(&self) -> bool {
        self.y > 0.0
    }

    fn confirmed_at(&self) -> u64 {
        if self.approach_count == CONFIRM_REPORTS {
            self.timestamp
        } else {
            0
        }
    }

    fn matches(&self, other: &Self, dt: f64) -> bool {
        // KINGBEAKSUU/v80 position and relative-speed tolerances. Keep x signed
        // for the rear approach check and account for motion between scans.
        (self.x - (other.x + other.speed * dt)).abs() <= 2.0
            && (self.y - other.y).abs() <= 1.5
            && (self.speed - other.speed).abs() <= 2.0
    }
}

fn signal_index(parser: &Parser, addr: u32, name: &str) -> Option<usize> {
    parser
        .dbc
        .messages
        .get(&addr)?
        .signals
        .iter()
        .position(|s| s.name == name)
}

fn object_id_all(parser: &Parser, addr: u32) -> &[f64] {
    let Some(idx) = signal_index(parser, addr, "OBJECT_ID") else {
        return &[];
    };
    parser
        .states
        .get(&addr)
        .and_then(|s| s.all_values.get(idx))
        .map_or(&[], Vec::as_slice)
}

fn observation(ts: u64, parser: &Parser, addr: u32, v_ego: f64) -> Option<Slot> {
    let state = parser.states.get(&addr)?;
    let read = |name: &str| -> Option<f64> {
        let idx = signal_index(parser, addr, name)?;
        state.values.get(idx).copied()
    };
    let obj_raw = read("OBJECT_ID")?.trunc() as i64;
    let x = read("LONG_DIST")?;
    let y = read("LAT_DIST")?;
    let speed = read("REL_SPEED")?;
    let obj_len = read("OBJECT_LENGTH")?;
    if obj_raw <= 0 || !(1.5..=5.0).contains(&y.abs()) {
        return None;
    }
    let distance = if x >= 0.0 {
        x - obj_len * 0.5 - 0.1
    } else {
        -x
    };
    let near = distance < 7.0;
    // KINGBEAKSUU/v80 rear approach criteria. Reject saturated positive speeds.
    let closing = (-70.0..=-4.0).contains(&x)
        && (3.5..102.3).contains(&speed)
        && speed + v_ego >= 8.3
        && -x <= 3.5 * speed;
    if !(near || closing) {
        return None;
    }
    Some(Slot {
        timestamp: ts,
        object_id: obj_raw as u32,
        x,
        y,
        speed,
        near,
        approach_count: u8::from(closing),
    })
}

#[derive(Default)]
pub struct Gv80CornerRadar {
    clearance: crate::rear_opening::ScanClearance,
    gaps: [crate::rear_opening::SignedRearGap; 2],
    gap_scans: BTreeMap<u32, (u64, crate::rear_opening::Observation)>,
    slots: BTreeMap<u32, Slot>,
    last_rx: BTreeMap<u32, u64>,
    /// `[0]` = right (`left == false`), `[1]` = left (`left == true`).
    hold_until: [u64; 2],
    last_time: u64,
    silent_ns: u64,
}

impl Gv80CornerRadar {
    pub(super) fn clearance_mask(&mut self, now: u64, available: bool, blind: [bool; 2]) -> u8 {
        if !available {
            self.clearance.reset(now);
            return 0;
        }
        self.clearance.mask(&self.gaps, blind)
    }

    fn handoff(
        &self,
        addr: u32,
        slot: &Slot,
        updates: &BTreeMap<u32, Option<Slot>>,
        parser: &Parser,
    ) -> Option<Slot> {
        // Require a unique move within one sensor. Silence from the old address
        // is not evidence that it was vacated. Never chain moves within a batch.
        let left_bank = addr < RIGHT_BANK_START;
        let old: Vec<u32> = self
            .slots
            .iter()
            .filter(|&(&a, s)| (a < RIGHT_BANK_START) == left_bank && s.object_id == slot.object_id)
            .map(|(&a, _)| a)
            .collect();
        if old.len() != 1 {
            return None;
        }
        let source = old[0];
        if !updates.contains_key(&source)
            || self.last_rx.get(&source) != Some(&slot.timestamp)
            || object_id_all(parser, source).len() != 1
        {
            return None;
        }
        let target_id = f64::from(slot.object_id);
        if updates.keys().any(|&a| {
            a != addr
                && (a < RIGHT_BANK_START) == left_bank
                && object_id_all(parser, a)
                    .iter()
                    .any(|&v| (v - target_id).abs() < 0.5)
        }) {
            return None;
        }
        self.slots.get(&source).cloned()
    }

    pub(crate) fn objects(&self) -> Vec<(bool, bool, u64)> {
        // Keep confirmations independent. Pair opposite sensors one-to-one only
        // for the decision, retaining either near guard and the actual confirmation time.
        let mut result = Vec::with_capacity(self.slots.len());
        if self.slots.len() < 2 {
            for slot in self.slots.values() {
                result.push((slot.left(), slot.near, slot.confirmed_at()));
            }
            return result;
        }
        let mut right: Vec<&Slot> = self
            .slots
            .iter()
            .filter(|&(&a, _)| a >= RIGHT_BANK_START)
            .map(|(_, s)| s)
            .collect();
        for (&addr, slot) in &self.slots {
            if addr >= RIGHT_BANK_START {
                continue;
            }
            if let Some(pos) = right
                .iter()
                .position(|other| slot.left() == other.left() && slot.matches(other, 0.0))
            {
                let other = right.remove(pos);
                result.push((
                    slot.left(),
                    slot.near || other.near,
                    slot.confirmed_at().max(other.confirmed_at()),
                ));
            } else {
                result.push((slot.left(), slot.near, slot.confirmed_at()));
            }
        }
        for slot in right {
            result.push((slot.left(), slot.near, slot.confirmed_at()));
        }
        result
    }

    pub fn update(&mut self, parser: &Parser, mut ret: car_state::Builder<'_>, mut now: u64) {
        // A completely empty CAN update freezes the parser clock. Let evidence
        // expire in that case, but never confirm an object by polling.
        if now < self.last_time {
            self.gap_scans.clear();
            self.clearance.reset(0);
            self.slots.clear();
            self.last_rx.clear();
            self.hold_until = [0, 0];
        }
        self.silent_ns = if now == self.last_time {
            self.silent_ns.saturating_add(POLL_NS)
        } else {
            0
        };
        self.last_time = now;
        now = now.saturating_add(self.silent_ns);
        for until in &mut self.hold_until {
            if now >= *until {
                *until = 0;
            }
        }

        let v_ego = f64::from(ret.reborrow_as_reader().get_v_ego());
        let mut updates: BTreeMap<u32, Option<Slot>> = BTreeMap::new();
        for (&addr, state) in &parser.states {
            if !object_id_all(parser, addr).is_empty() {
                let ts = state.timestamps.back().copied().unwrap_or(0);
                let prev_rx = self.last_rx.get(&addr).copied().unwrap_or(0);
                if prev_rx < ts && now >= ts && now - ts <= MAX_AGE_NS {
                    self.last_rx.insert(addr, ts);
                    updates.insert(addr, observation(ts, parser, addr, v_ego));
                }
            }
        }

        for &addr in updates.keys() {
            let state = &parser.states[&addr];
            let read = |name| {
                signal_index(parser, addr, name)
                    .and_then(|idx| state.values.get(idx).copied())
                    .unwrap_or(f64::NAN)
            };
            let id = read("OBJECT_ID") as i64;
            let key = if id > 0 && addr >= RIGHT_BANK_START {
                id + 128
            } else {
                id
            };
            self.gap_scans.insert(
                addr,
                (
                    self.last_rx[&addr],
                    (key, read("LONG_DIST"), read("LAT_DIST"), read("REL_SPEED")),
                ),
            );
        }
        let complete = self.gap_scans.len() == 30
            && self
                .gap_scans
                .values()
                .all(|&(t, _)| t <= now && now - t <= MAX_AGE_NS)
            && updates
                .keys()
                .all(|&addr| object_id_all(parser, addr).len() == 1);
        let mut blocked = 0;
        for (s, gap) in self.gaps.iter_mut().enumerate() {
            if !complete {
                gap.invalidate();
            } else if !updates.is_empty() {
                gap.update(
                    now,
                    self.gap_scans.values().filter_map(|&(_, (key, x, y, v))| {
                        (key != 0 && (y < 0.) == (s == 1)).then_some((key, x, y.abs(), v))
                    }),
                );
            }
            if gap.blocked() {
                blocked |= 1 << s;
            }
        }
        if !complete {
            self.clearance.reset(if self.gap_scans.len() == 30 { now } else { 0 });
        } else if !updates.is_empty() {
            self.clearance.observe(
                self.gap_scans.values().copied(),
                &self.gaps,
                MIN_INTERVAL_NS..=MAX_AGE_NS,
            );
        }
        ret.set_rear_gap_blocked(blocked);

        let mut confirmed_counts: Vec<(u32, u8)> = Vec::new();
        for (&addr, opt_slot) in &updates {
            let Some(slot) = opt_slot else {
                continue;
            };
            if slot.approach_count == 0 || object_id_all(parser, addr).len() != 1 {
                continue;
            }
            let previous = self
                .slots
                .get(&addr)
                .filter(|p| p.object_id == slot.object_id)
                .cloned()
                .or_else(|| self.handoff(addr, slot, &updates, parser));
            let Some(previous) = previous else {
                continue;
            };
            // A fast approach can cover more than the spatial tolerance in one scan.
            if slot.timestamp >= previous.timestamp {
                let elapsed = slot.timestamp - previous.timestamp;
                if (MIN_INTERVAL_NS..=MAX_AGE_NS).contains(&elapsed)
                    && slot.matches(&previous, elapsed as f64 * 1e-9)
                {
                    confirmed_counts.push((addr, CONFIRM_REPORTS.min(previous.approach_count + 1)));
                }
            }
        }
        for (addr, count) in confirmed_counts {
            if let Some(Some(slot)) = updates.get_mut(&addr) {
                slot.approach_count = count;
            }
        }

        for (addr, opt_slot) in updates {
            match opt_slot {
                Some(slot) => {
                    self.slots.insert(addr, slot);
                }
                None => {
                    self.slots.remove(&addr);
                }
            }
        }
        self.slots
            .retain(|_, slot| now >= slot.timestamp && now - slot.timestamp <= MAX_AGE_NS);

        let mut left_bs = ret.reborrow_as_reader().get_left_blindspot();
        let mut right_bs = ret.reborrow_as_reader().get_right_blindspot();
        for (left, near, confirmed_at) in self.objects() {
            if confirmed_at > 0 {
                let idx = usize::from(left);
                self.hold_until[idx] =
                    self.hold_until[idx].max(confirmed_at.saturating_add(HOLD_NS));
            }
            if near {
                if left {
                    left_bs = true;
                } else {
                    right_bs = true;
                }
            }
        }

        // Only supplement the stock BSD and ssikssik-pilot proximity guards.
        left_bs |= now < self.hold_until[1];
        right_bs |= now < self.hold_until[0];
        ret.set_left_blindspot(left_bs);
        ret.set_right_blindspot(right_bs);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::Builder;
    use openpilot_can::{Frame, Packet};

    fn make_parser() -> Parser {
        let base = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        open_parser(&base, 1, 0).unwrap().unwrap()
    }

    fn frame(x: f64, y: f64, speed: f64, obj: u128, addr: u32, bus: u8) -> Frame {
        let x_raw = ((x * 10.0).round() as i64 & 2047) as u128;
        let y_raw = ((y * 20.0).round() as i64 & 4095) as u128;
        let s_raw = ((speed * 10.0).round() as i64 & 2047) as u128;
        let bits: u128 = (obj << 24)
            | (44u128 << 41)
            | (x_raw << 64)
            | (y_raw << 75)
            | (s_raw << 87);
        let mut data = [0u8; 24];
        data[..16].copy_from_slice(&bits.to_le_bytes());
        Frame {
            address: addr,
            data: data.to_vec(),
            bus,
        }
    }

    #[test]
    fn clearance_requires_new_banks_and_resets_on_warning_or_missing_input() {
        let mut parser = make_parser();
        let mut radar = Gv80CornerRadar::default();
        for i in 0..42 {
            let ms = 1000 + i * 25;
            let frames = addrs()
                .filter(|&addr| (addr >= RIGHT_BANK_START) == (i % 2 == 1))
                .map(|a| frame(-0.1, 0., 0., 0, a, 1))
                .collect();
            step(&mut parser, &mut radar, ms, frames);
            let mask = radar.clearance_mask(ms * 1_000_000, true, [false; 2]);
            assert_eq!(mask, if i == 41 { 3 } else { 0 });
        }
        let now = 2_025_000_000;
        assert_eq!(radar.clearance_mask(now, true, [true, false]), 2);
        assert_eq!(radar.clearance_mask(now, true, [false; 2]), 2);
        assert_eq!(radar.clearance_mask(now, false, [false; 2]), 0);
        assert_eq!(radar.clearance_mask(now, true, [false; 2]), 0);
    }

    #[test]
    fn signed_gap_uses_complete_banks_and_rechecks_on_reversal() {
        let mut parser = make_parser();
        let mut radar = Gv80CornerRadar::default();
        for i in 0..42 {
            let now = (100 + i) * 50_000_000;
            let frames = addrs().map(|addr| {
                if addr == 0x279 {
                    frame(-28. - i as f64 * 0.1, -3.5, if i <= 40 { -2. } else { 4. }, 7, addr, 1)
                } else {
                    frame(-0.1, 0., 0., 0, addr, 1)
                }
            }).collect();
            parser.update(&[Packet { mono_time: now, frames }]).unwrap();
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            radar.update(&parser, ret.reborrow(), now);
            let mask = radar.clearance_mask(now, true, [false; 2]);
            assert_eq!(mask & 2, if i == 40 { 2 } else { 0 });
            assert_eq!(ret.into_reader().get_rear_gap_blocked(), if i == 40 { 0 } else { 2 });
        }
    }

    fn step(
        parser: &mut Parser,
        radar: &mut Gv80CornerRadar,
        ms: u64,
        frames: Vec<Frame>,
    ) -> (bool, bool) {
        let packets = vec![Packet {
            mono_time: ms * 1_000_000,
            frames,
        }];
        parser.update(&packets).unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        radar.update(parser, ret.reborrow(), ms * 1_000_000);
        let r = ret.into_reader();
        (r.get_left_blindspot(), r.get_right_blindspot())
    }

    #[test]
    fn optional_parser_enforces_24b_size_and_never_trips_can_validity() {
        let mut parser = make_parser();
        assert_eq!(parser.states.len(), 30);
        assert!(parser.states.values().all(|s| s.enforce_size && s.ignore_alive));
        for i in 0..20 {
            parser
                .update(&[Packet {
                    mono_time: 1_000_000_000 + i * 100_000_000,
                    frames: Vec::new(),
                }])
                .unwrap();
        }
        assert!(parser.can_valid());
        assert!(!parser.bus_timeout());

        // Missing DBC returns Ok(None) cleanly.
        let tmp = tempfile::tempdir().unwrap();
        assert!(open_parser(&tmp.path().join("hyundai_canfd_generated.dbc"), 1, 0)
            .unwrap()
            .is_none());
    }

    #[test]
    fn three_reports_confirm_then_bounded_600ms_hold_and_no_poll_reconfirm() {
        for (addr, side, expected) in [(0x241, 1.0, (true, false)), (0x287, -1.0, (false, true))] {
            let mut parser = make_parser();
            let mut radar = Gv80CornerRadar::default();
            for i in 0..3u64 {
                let flags = step(
                    &mut parser,
                    &mut radar,
                    1000 + 50 * i,
                    vec![frame(-45.0 + 0.75 * i as f64, side * 3.5, 15.0, 7, addr, 1)],
                );
                assert_eq!(flags, if i == 2 { expected } else { (false, false) });
            }
            assert_eq!(step(&mut parser, &mut radar, 1699, Vec::new()), expected);
            assert_eq!(
                step(&mut parser, &mut radar, 1701, Vec::new()),
                (false, false)
            );
        }

        // Single report is never reconfirmed by polling.
        let mut parser = make_parser();
        let mut radar = Gv80CornerRadar::default();
        for i in 0..80u64 {
            let frames = if i == 0 {
                vec![frame(-45.0, 3.5, 15.0, 7, 0x241, 1)]
            } else {
                Vec::new()
            };
            assert_eq!(
                step(&mut parser, &mut radar, 1000 + i * 10, frames),
                (false, false)
            );
        }
    }

    #[test]
    fn near_objects_expire_per_slot_and_preserve_existing_oem_bsd() {
        let mut parser = make_parser();
        let mut radar = Gv80CornerRadar::default();
        assert_eq!(
            step(
                &mut parser,
                &mut radar,
                1000,
                vec![frame(6.0, 3.5, 15.0, 7, 0x241, 1)]
            ),
            (true, false)
        );
        assert_eq!(
            step(
                &mut parser,
                &mut radar,
                1050,
                vec![frame(-6.0, -3.0, 15.0, 7, 0x279, 1)]
            ),
            (true, true)
        );
        assert_eq!(
            step(
                &mut parser,
                &mut radar,
                1100,
                vec![frame(-5.0, -3.0, 15.0, 7, 0x279, 1)]
            ),
            (false, true)
        );
        // Existing OEM leftBlindspot is additive and never cleared.
        parser
            .update(&[Packet {
                mono_time: 1_110_000_000,
                frames: vec![frame(-5.0, -3.0, 15.0, 0, 0x279, 1)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_left_blindspot(true);
        radar.update(&parser, ret.reborrow(), 1_110_000_000);
        let r = ret.into_reader();
        assert!(r.get_left_blindspot());
        assert!(!r.get_right_blindspot());
    }

    #[test]
    fn continuous_slot_move_handoff_cross_bank_pairing_and_frozen_clock_expiry() {
        // Continuous slot move in same bank preserves confirmation.
        for (addr, new_addr, side) in [(0x241, 0x242, 1.0), (0x27b, 0x279, -1.0)] {
            let mut parser = make_parser();
            let mut radar = Gv80CornerRadar::default();
            for (ms, x) in [(1000, -45.0), (1050, -44.2)] {
                assert_eq!(
                    step(
                        &mut parser,
                        &mut radar,
                        ms,
                        vec![frame(x, side * 3.5, 15.0, 7, addr, 1)]
                    ),
                    (false, false)
                );
            }
            assert_eq!(
                step(
                    &mut parser,
                    &mut radar,
                    1100,
                    vec![
                        frame(-45.0, side * 3.5, 15.0, 0, addr, 1),
                        frame(-43.5, side * 3.5, 15.0, 7, new_addr, 1),
                    ]
                ),
                (side > 0.0, side < 0.0)
            );
            assert_eq!(step(&mut parser, &mut radar, 1700, Vec::new()), (false, false));
        }

        // Cross-bank matching is 1-to-1 and never shares confirmations across banks.
        let mut parser = make_parser();
        let mut radar = Gv80CornerRadar::default();
        for (ms, addr, obj) in [
            (1000, 0x241, 7),
            (1029, 0x279, 11),
            (1050, 0x241, 7),
            (1079, 0x279, 11),
        ] {
            assert_eq!(
                step(
                    &mut parser,
                    &mut radar,
                    ms,
                    vec![frame(-45.0, 3.5, 15.0, obj, addr, 1)]
                ),
                (false, false)
            );
        }
        assert_eq!(radar.objects().len(), 1);
        assert_eq!(
            step(
                &mut parser,
                &mut radar,
                1100,
                vec![frame(-45.0, 3.5, 15.0, 7, 0x241, 1)]
            ),
            (true, false)
        );
        // Frozen clock (empty CAN updates) still expires hold after ~70 * 10ms polls.
        let mut last = (true, false);
        for _ in 0..70 {
            parser.update(&[]).unwrap();
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            radar.update(&parser, ret.reborrow(), 1_100_000_000);
            let r = ret.into_reader();
            last = (r.get_left_blindspot(), r.get_right_blindspot());
        }
        assert_eq!(last, (false, false));

        // 32-byte frame on 0x241 is rejected by enforce_size.
        let mut parser = make_parser();
        let mut radar = Gv80CornerRadar::default();
        assert_eq!(
            step(
                &mut parser,
                &mut radar,
                1000,
                vec![Frame {
                    address: 0x241,
                    data: vec![0xff; 32],
                    bus: 1,
                }]
            ),
            (false, false)
        );
        assert!(!parser.raw.contains_key(&0x241));
    }
}
