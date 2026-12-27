//! Guided fork from the 8-byte ADASIS SEGMENT/STUB messages, the port of
//! `common/navi_fork.py` and `hyundai/navi_fork.py`.
//!
//! The road and its branch must be described for both the chosen path and the alternative.
//! The side is relative to the alternative, never a lane index.
use super::super::Error;
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};
use std::collections::VecDeque;

const SECOND: u64 = 1_000_000_000;
const NODE_TOLERANCE_M: f64 = 20.;
const PAIR_WINDOW_NS: u64 = 8 * SECOND;
const MAX_AGE_NS: u64 = 120 * SECOND;
const MAX_DISTANCE_M: f64 = 2000.;

const SEGMENT: u32 = 0x4b9;
const ALTERNATE: u32 = 0x4c1;
const STUB: u32 = 0x4bf;
const PATH: u8 = 8;
const OTHER_PATH: u8 = 9;
const ROAD_FORM: u8 = 5;

#[derive(Clone, Copy, Debug)]
struct Branch {
    stamp: u64,
    target: f64,
    selected: bool,
    form: u8,
    lanes: u8,
    /// None for the road segment, degrees (right positive) for its branch.
    angle: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
struct Fork {
    target: f64,
    stamp: u64,
    /// 1 left, 2 right, 0 ambiguous.
    side: u8,
}

#[derive(Debug, Default)]
struct SelectedFork {
    records: VecDeque<Branch>,
    forks: VecDeque<Fork>,
}

impl SelectedFork {
    fn clear(&mut self) {
        self.records.clear();
        self.forks.clear();
    }

    fn add(&mut self, record: Branch) {
        if self.records.len() == 64 {
            self.records.pop_front();
        }
        self.records.push_back(record);
        // [chosen road, chosen branch, other road, other branch]
        let mut parts = [None; 4];
        for part in self.records.iter().rev() {
            if record.stamp.saturating_sub(part.stamp) > PAIR_WINDOW_NS {
                break;
            }
            if (part.target - record.target).abs() < NODE_TOLERANCE_M {
                let index = usize::from(!part.selected) * 2 + usize::from(part.angle.is_some());
                parts[index].get_or_insert(*part);
            }
        }
        let [Some(road), Some(chosen), Some(other_road), Some(other)] = parts else {
            return;
        };
        let all = [road, chosen, other_road, other];
        let targets = all.map(|part| part.target);
        let spread = targets.iter().copied().fold(f64::MIN, f64::max)
            - targets.iter().copied().fold(f64::MAX, f64::min);
        let (Some(a), Some(b)) = (chosen.angle, other.angle) else {
            return;
        };
        if spread >= NODE_TOLERANCE_M {
            return;
        }
        // Two bends in the same direction, a straight alternative and compound
        // turns do not establish a left/right split on the verified road type.
        let matches = all
            .iter()
            .all(|part| part.form == ROAD_FORM && (1..=14).contains(&part.lanes))
            && chosen.lanes == road.lanes
            && other.lanes == other_road.lanes;
        let side = if matches && a * b < 0. && (5. ..45.).contains(&(a - b).abs()) {
            if a < b {
                1
            } else {
                2
            }
        } else {
            0
        };
        if let Some(fork) = self
            .forks
            .iter_mut()
            .find(|fork| (fork.target - chosen.target).abs() < NODE_TOLERANCE_M)
        {
            // Repeat messages cannot move the target or rearm a conflict.
            if fork.side != side {
                fork.side = 0;
            }
            return;
        }
        if self.forks.len() == 16 {
            self.forks.pop_front();
        }
        self.forks.push_back(Fork {
            target: chosen.target,
            stamp: record.stamp,
            side,
        });
    }

    fn guidance(&self, now: u64, distance: f64) -> Option<(u8, f64)> {
        let (index, first) = self
            .forks
            .iter()
            .enumerate()
            .filter(|(_, fork)| fork.target > distance - 30.)
            .min_by(|(_, a), (_, b)| a.target.total_cmp(&b.target))?;
        let age = now.checked_sub(first.stamp)?;
        let remaining = first.target - distance;
        let alone = self
            .forks
            .iter()
            .enumerate()
            .all(|(i, fork)| i == index || (fork.target - first.target).abs() >= 60.);
        (first.side != 0
            && (SECOND..=MAX_AGE_NS).contains(&age)
            && remaining > 0.
            && remaining <= MAX_DISTANCE_M
            && alone)
            .then_some((first.side, remaining))
    }
}

pub(in crate::brands::hyundai) struct Context {
    pub bus: u8,
    pub now: u64,
    pub distance: f64,
    /// `Turn::implicit_route`.
    pub route: Option<(u8, u64)>,
    pub curve_path: Option<u8>,
}

#[derive(Debug, Default)]
pub struct ForkReceiver {
    matcher: SelectedFork,
    last_time: u64,
    distance: f64,
    /// 0 while no selected route is known.
    route_time: u64,
    reset_time: u64,
}

impl ForkReceiver {
    fn clear(&mut self) {
        self.route_time = 0;
        self.matcher.clear();
    }

    fn consume(&mut self, stamp: u64, address: u32, data: [u8; 8]) {
        if address == SEGMENT && data == [0xff; 8] {
            return;
        }
        let raw = u64::from_le_bytes(data);
        let offset = raw & 0x1fff;
        let path = (raw >> 13) as u8 & 63;
        let route = (raw >> 22) & 3;
        let (selected, road, angle) = match address {
            SEGMENT => {
                if route != 1 || path != PATH || offset == 0x1fff {
                    self.clear();
                    return;
                }
                self.route_time = stamp;
                (true, data[4], None)
            }
            ALTERNATE => {
                if path != OTHER_PATH || route != 0 {
                    return;
                }
                (false, data[4], None)
            }
            _ => {
                let selected = match (data[3], (raw >> 21) & 7) {
                    (0xa9, 0) => true,
                    (0x49, 1) => false,
                    _ => return,
                };
                if path != PATH {
                    return;
                }
                if data[4] & 8 == 0 {
                    self.clear();
                    return;
                }
                let angle = f64::from(i8::from_le_bytes([data[5]])) * 1.40625;
                (selected, data[6], Some(angle))
            }
        };
        if self.route_time != 0 && (1..=2500).contains(&offset) {
            self.matcher.add(Branch {
                stamp,
                target: self.distance + offset as f64,
                selected,
                form: road & 15,
                lanes: road >> 4,
                angle,
            });
        }
    }

    /// `(side, metres)` to the guided fork. Call after CAN validity is final.
    pub(in crate::brands::hyundai) fn update(
        &mut self,
        packets: &[Packet],
        input: &Context,
        ret: car_state::Reader<'_>,
    ) -> Result<Option<(u8, f64)>, Error> {
        let now = input.now;
        let v_ego = ret.get_v_ego();
        let Some((_, reset_time)) = input.route.filter(|(path, _)| {
            *path == PATH
                && ret.get_can_valid()
                && !ret.get_can_timeout()
                && input.distance.is_finite()
                && v_ego.is_finite()
        }) else {
            self.clear();
            self.last_time = now;
            return Ok(None);
        };
        if ret.get_gear_shifter()? != GearShifter::Drive {
            self.clear();
            self.last_time = now;
            return Ok(None);
        }
        if now == self.last_time {
            return Ok(None); // No new CAN tick. Never refresh a cached instruction.
        }
        if now < self.last_time
            || now - self.last_time > SECOND
            || input.distance < self.distance - 0.5
        {
            self.clear();
            self.distance = input.distance;
        }
        self.distance = self.distance.max(input.distance);
        // Never join records across a stale packet, a lost reset or the previous route.
        let mut frames = Vec::new();
        for source in [SEGMENT, ALTERNATE, STUB] {
            for packet in packets {
                for frame in &packet.frames {
                    if frame.address != source || frame.bus != input.bus {
                        continue;
                    }
                    let Ok(data) = <[u8; 8]>::try_from(frame.data.as_slice()) else {
                        continue;
                    };
                    let stamp = packet.mono_time;
                    if stamp <= self.last_time
                        || now.checked_sub(stamp).is_none_or(|age| age > SECOND)
                    {
                        self.clear();
                        self.last_time = now;
                        return Ok(None);
                    }
                    frames.push((stamp, source, data));
                }
            }
        }
        self.last_time = now;
        if reset_time != self.reset_time {
            // A cancelled route and its replacement can share one CAN batch.
            // Forget the old forks before reading it.
            self.reset_time = reset_time;
            self.clear();
        }
        frames.sort_by_key(|(stamp, _, _)| *stamp);
        for (stamp, address, data) in frames {
            // The SEGMENT that starts a route carries the reset time itself.
            if stamp > reset_time || (address == SEGMENT && stamp == reset_time) {
                self.consume(stamp, address, data);
            }
        }
        if self.route_time == 0
            || now.saturating_sub(self.route_time) > 600 * SECOND
            || f64::from(v_ego) < 15. / 3.6
            || !ret.get_vehicle_navi_curve_road_allowed()
            || !ret.get_vehicle_navi_curve_route_active()
            || ret.get_vehicle_navi_curve_route_state() != 1
            || input.curve_path != Some(PATH)
            || ret.get_vehicle_navi_turn_source() != 2
            || ret.get_vehicle_navi_turn_info() != -1
        {
            return Ok(None);
        }
        Ok(self.matcher.guidance(now, self.distance))
    }
}

#[cfg(test)]
mod tests;
