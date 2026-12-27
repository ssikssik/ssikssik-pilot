//! Cluster side view in reverse (`0x400`), the port of `opendbc/car/hyundai/reverse_bvm.py`.
//!
//! A request only follows a fresh, idle stock frame at its 5 Hz rate. A stock view always wins.
//! `CanfdReverseBvmSide` is a new opt-in key, so a retired lab setting cannot start the display.
use super::Error;
use openpilot_can::{Frame, Packet};
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};

const SVM_STATUS: u32 = 0x400;
const IDLE: [u8; 8] = [0; 8];
const PERIOD_NS: u64 = 200_000_000;
const FRESH_NS: u64 = 50_000_000;
const TICK_NS: u64 = 10_000_000;
const REVERSE_CONFIRM_NS: u64 = 100_000_000;
const STEERING_MODE: i32 = 3;
const FIRST_VIEW_DEG: f32 = 12.;
const SWITCH_VIEW_DEG: f32 = 18.;
const STEERING_CONFIRM_NS: u64 = 150_000_000;

const fn fresh(now: u64, then: u64) -> bool {
    matches!(now.checked_sub(then), Some(age) if age <= FRESH_NS)
}

/// Stock frames, collected with the other CAN inputs.
#[derive(Debug, Default)]
pub struct Stock {
    /// Newest frame of any content.
    seen: u64,
    last_idle: Option<u64>,
    /// The last two idle frames when they are one 5 Hz period apart.
    idle_pair: Option<(u64, u64)>,
}

impl Stock {
    pub fn observe(&mut self, packets: &[Packet], ecan: u8) {
        let batch = packets.last().map_or(0, |packet| packet.mono_time);
        for packet in packets {
            for frame in &packet.frames {
                if frame.address != SVM_STATUS || frame.bus != ecan || frame.data.len() > 64 {
                    continue;
                }
                let now = packet.mono_time;
                self.seen = now;
                self.idle_pair = None;
                if frame.data != IDLE || !fresh(batch, now) {
                    // A stock view, a malformed frame or a gap cancels any unsent request.
                    self.last_idle = None;
                    continue;
                }
                self.idle_pair = self.last_idle.and_then(|last| {
                    now.checked_sub(last)
                        .is_some_and(|gap| gap.abs_diff(PERIOD_NS) <= FRESH_NS)
                        .then_some((last, now))
                });
                self.last_idle = Some(now);
            }
        }
    }
}

#[derive(Debug, Default)]
pub struct ReverseBvm {
    side: i32,
    /// Only frames after this time count. Set when the setting is turned on.
    since: u64,
    /// The idle frame that was already answered or dropped.
    done: u64,
    next_tx: u64,
    reverse_since: Option<u64>,
    last_view: Option<u8>,
    candidate: Option<u8>,
    candidate_since: u64,
    last_sample: Option<u64>,
}

impl ReverseBvm {
    fn reset_steering(&mut self) {
        self.last_view = None;
        self.candidate = None;
        self.last_sample = None;
    }

    fn configure(&mut self, stock: &Stock, side: i32, ecan: u8) {
        // Panda allows this frame on its bus 0 only. A-CAN can use the same ID for radar tracks.
        let side = if ecan.is_multiple_of(4) && matches!(side, 1..=STEERING_MODE) {
            side
        } else {
            0
        };
        if side == self.side {
            return;
        }
        self.reset_steering();
        if self.side == 0 {
            self.since = stock.seen;
            self.reverse_since = None;
        }
        self.side = side;
    }

    /// Follow the wheel direction, including in R. Leave a view only after a larger,
    /// sustained turn to the opposite side.
    fn steering_view(&mut self, angle: f32, now: u64) -> Option<u8> {
        let limit = if self.last_view.is_some() {
            SWITCH_VIEW_DEG
        } else {
            FIRST_VIEW_DEG
        };
        let target = if angle >= limit {
            Some(3)
        } else if angle <= -limit {
            Some(6)
        } else {
            None
        };
        if target != self.candidate || !self.last_sample.is_some_and(|last| fresh(now, last)) {
            self.candidate = target;
            self.candidate_since = now;
        }
        self.last_sample = Some(now);
        if target.is_some() && now - self.candidate_since >= STEERING_CONFIRM_NS {
            target
        } else {
            self.last_view
        }
    }

    pub fn update(
        &mut self,
        stock: &Stock,
        side: i32,
        ecan: u8,
        cs: car_state::Reader<'_>,
        now: u64,
    ) -> Result<Option<Frame>, Error> {
        self.configure(stock, side, ecan);
        if self.side == 0 {
            return Ok(None);
        }
        let steering = self.side == STEERING_MODE;
        let angle = cs.get_steering_angle_deg();
        if !cs.get_can_valid()
            || cs.get_can_timeout()
            || cs.get_gear_shifter()? != GearShifter::Reverse
            || (steering && (cs.get_vehicle_sensors_invalid() || !angle.is_finite()))
        {
            if self.reverse_since.take().is_some() {
                self.reset_steering();
            }
            self.done = stock.seen;
            return Ok(None);
        }
        let reverse_since = *self.reverse_since.get_or_insert(now);
        // Sample at the control rate, even between 5 Hz camera frames.
        let view = match self.side {
            1 => Some(3),
            2 => Some(6),
            _ => self.steering_view(angle, now),
        };
        let Some(idle) = stock
            .idle_pair
            .filter(|(first, idle)| *first > self.since && *idle > self.done)
            .map(|(_, idle)| idle)
        else {
            return Ok(None);
        };
        // Ignore brief R indications during a gear change.
        let Some(view) = view.filter(|_| {
            now.saturating_sub(reverse_since) >= REVERSE_CONFIRM_NS && fresh(now, idle)
        }) else {
            self.done = idle;
            return Ok(None);
        };
        // Allow one control tick of jitter without drift. One reply per idle frame,
        // 5 Hz on average, and never a periodic off command.
        if now + TICK_NS < self.next_tx {
            return Ok(None);
        }
        self.done = idle;
        self.next_tx = now.max(self.next_tx) + PERIOD_NS;
        // Remember only a view actually requested, never an unsent candidate.
        self.last_view = Some(view);
        Ok(Some(Frame {
            address: SVM_STATUS,
            data: vec![0, 0, 0, 0, view, 0, 0, 0],
            bus: ecan,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::{Builder, HeapAllocator};

    const TICK: u64 = TICK_NS;

    struct Rig {
        bvm: ReverseBvm,
        stock: Stock,
        cs: Builder<HeapAllocator>,
        side: i32,
        ecan: u8,
    }

    impl Rig {
        fn new(side: i32, angle: f32) -> Self {
            let mut rig = Self {
                bvm: ReverseBvm::default(),
                stock: Stock::default(),
                cs: Builder::new_default(),
                side,
                ecan: 0,
            };
            let mut cs = rig.cs.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(GearShifter::Reverse);
            cs.set_steering_angle_deg(angle);
            // The setting is on before the first stock frame.
            rig.bvm.configure(&rig.stock, side, rig.ecan);
            rig
        }

        fn cs(&mut self) -> car_state::Builder<'_> {
            self.cs.get_root().unwrap()
        }

        fn at(&mut self, now: u64, frame: Option<(&[u8], u8)>) -> Option<u8> {
            let frames = frame
                .map(|(data, bus)| Frame {
                    address: SVM_STATUS,
                    data: data.to_vec(),
                    bus,
                })
                .into_iter()
                .collect();
            self.stock.observe(
                &[Packet {
                    mono_time: now,
                    frames,
                }],
                self.ecan,
            );
            let sent = self
                .bvm
                .update(
                    &self.stock,
                    self.side,
                    self.ecan,
                    self.cs.get_root_as_reader().unwrap(),
                    now,
                )
                .unwrap()?;
            assert_eq!((sent.address, sent.bus), (0x400, self.ecan));
            assert_eq!(sent.data.len(), 8);
            assert!(sent.data.iter().enumerate().all(|(i, v)| i == 4 || *v == 0));
            Some(sent.data[4])
        }

        /// One control tick with an idle stock frame every 200 ms from `phase`.
        fn tick(&mut self, i: u64, phase: u64) -> Option<(u64, u8)> {
            let idle = (i % 20 == phase).then_some((&IDLE[..], self.ecan));
            self.at((i + 1) * TICK, idle).map(|view| (i, view))
        }
    }

    #[test]
    fn follows_each_idle_frame_only_in_reverse() {
        for (side, view) in [(1, 3), (2, 6)] {
            let mut rig = Rig::new(side, 0.);
            let sent: Vec<_> = (0..121).filter_map(|i| rig.tick(i, 7)).collect();
            assert_eq!(sent, [27, 47, 67, 87, 107].map(|i| (i, view)));
            rig.cs().set_gear_shifter(GearShifter::Drive);
            assert!((121..200).all(|i| rig.tick(i, 7).is_none()));
        }
    }

    #[test]
    fn never_free_runs_after_the_stock_frames_stop() {
        let mut rig = Rig::new(1, 0.);
        let mut sent = Vec::new();
        for i in 0..800 {
            let now = (i + 1) * TICK + (i % 7) * 100_000;
            let idle = (i < 600 && i % 20 == 0).then_some((&IDLE[..], 0));
            if rig.at(now, idle).is_some() {
                sent.push(i);
            }
        }
        assert_eq!(sent, (20..600).step_by(20).collect::<Vec<_>>());
    }

    #[test]
    fn side_changes_and_turning_off_apply_at_once() {
        let mut rig = Rig::new(1, 0.);
        let mut sent = Vec::new();
        for i in 0..160 {
            rig.side = match i {
                0..=24 => 1,
                25..=74 => 2,
                75..=90 => 0,
                _ => 1,
            };
            sent.extend(rig.tick(i, 1));
        }
        // Turning it on again needs two new idle frames.
        assert_eq!(sent, [(21, 3), (41, 6), (61, 6), (121, 3), (141, 3)]);
    }

    #[test]
    fn unsupported_layout_or_side_stays_off() {
        for (ecan, side) in [(1, 1), (5, 2), (1, 3), (0, -1), (0, 0), (0, 4), (0, 11)] {
            let mut rig = Rig::new(side, 30.);
            rig.ecan = ecan;
            assert!((0..100).all(|i| rig.tick(i, 1).is_none()));
        }
    }

    #[test]
    fn stock_view_or_unknown_payload_wins() {
        for data in [
            &[0; 7][..],
            &[0; 24],
            &[0, 0, 0, 0, 3, 0, 0, 0],
            &[0, 0, 0, 0, 6, 0, 0, 0],
            &[1, 0, 0, 0, 0, 0, 0, 0],
        ] {
            let mut rig = Rig::new(2, 0.);
            rig.ecan = 4;
            let sent: Vec<_> = (1u64..)
                .zip([&IDLE[..], data, &IDLE, &IDLE])
                .map(|(i, payload)| rig.at(i * PERIOD_NS, Some((payload, 4))))
                .collect();
            assert_eq!(sent, [None, None, None, Some(6)]);
        }
    }

    #[test]
    fn ineligible_frames_are_never_replayed() {
        for reason in 0..6 {
            let mut rig = Rig::new(1, 0.);
            assert_eq!(rig.at(PERIOD_NS, Some((&IDLE, 0))), None);
            let mut bus = 0;
            match reason {
                0 => rig.cs().set_gear_shifter(GearShifter::Park),
                1 => rig.cs().set_gear_shifter(GearShifter::Drive),
                2 => rig.cs().set_can_valid(false),
                3 => rig.cs().set_can_timeout(true),
                4 => bus = 1,
                _ => {}
            }
            if reason == 5 {
                // The frame arrives in time, but the controller runs late.
                rig.stock.observe(
                    &[Packet {
                        mono_time: 2 * PERIOD_NS,
                        frames: vec![Frame {
                            address: SVM_STATUS,
                            data: IDLE.to_vec(),
                            bus: 0,
                        }],
                    }],
                    0,
                );
                assert_eq!(rig.at(2 * PERIOD_NS + FRESH_NS + TICK, None), None);
            } else {
                assert_eq!(rig.at(2 * PERIOD_NS, Some((&IDLE, bus))), None);
            }
            let mut cs = rig.cs();
            cs.set_gear_shifter(GearShifter::Reverse);
            cs.set_can_valid(true);
            cs.set_can_timeout(false);
            assert!((1..55).all(|i| rig
                .at(2 * PERIOD_NS + FRESH_NS + (i + 1) * TICK, None)
                .is_none()));
        }
    }

    #[test]
    fn steering_confirms_a_turn_and_keeps_the_view_through_center() {
        for (sign, first, second) in [(1., 3, 6), (-1., 6, 3)] {
            let mut rig = Rig::new(3, 0.);
            let mut sent = Vec::new();
            for i in 0..162 {
                let angle = match i {
                    0..=30 => 11.9,
                    31..=61 => 12.,
                    88..=101 => -24.,
                    126..=141 => -18.,
                    _ if i % 2 == 1 => 17.9,
                    _ => -17.9,
                };
                rig.cs().set_steering_angle_deg(sign * angle);
                sent.extend(rig.tick(i, 1));
            }
            assert_eq!(
                sent,
                [
                    (61, first),
                    (81, first),
                    (101, first),
                    (121, first),
                    (141, second),
                    (161, second)
                ]
            );
        }
    }

    #[test]
    fn steering_does_not_reuse_the_previous_side() {
        for reset in 0..6 {
            let mut rig = Rig::new(3, 30.);
            let mut sent = Vec::new();
            for i in 0..101 {
                if i == 40 {
                    let mut cs = rig.cs();
                    cs.set_steering_angle_deg(0.);
                    match reset {
                        0 => cs.set_gear_shifter(GearShifter::Drive),
                        1 => cs.set_can_timeout(true),
                        2 => cs.set_can_valid(false),
                        3 => cs.set_vehicle_sensors_invalid(true),
                        4 => cs.set_steering_angle_deg(f32::NAN),
                        _ => rig.side = 0,
                    }
                }
                if i == 41 {
                    let (stock, bvm) = (rig.stock, rig.bvm);
                    rig = Rig::new(3, 0.);
                    (rig.stock, rig.bvm) = (stock, bvm);
                }
                if i == 85 {
                    rig.cs().set_steering_angle_deg(-13.);
                }
                sent.extend(rig.tick(i, 0));
            }
            assert_eq!(sent, [(20, 3), (100, 6)], "reset {reset}");
        }
    }
}
