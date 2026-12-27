use super::{Event, Input, Navigation};
use crate::brands::hyundai::{wire::Values, Error};
use num_traits::ToPrimitive;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventType {
    Camera,
    Bump,
    SpeedZone,
    SchoolZone,
}

#[derive(Clone, Copy)]
pub struct Profile {
    pub value: u32,
    pub offset: u32,
    pub counter: u32,
    pub update: u32,
    pub path: u8,
    pub profile_type: u8,
}

fn integer(data: &Values, name: &str, default: u32) -> Result<u32, Error> {
    data.get(name)
        .map(|v| v.to_u32().ok_or(Error::Numeric))
        .unwrap_or(Ok(default))
}

impl Profile {
    pub fn decode_slot1(slot1: [u8; 8]) -> Option<Self> {
        if slot1 == [0xff; 8] || slot1 == [0x00; 8] {
            return None;
        }
        let u = u64::from_le_bytes(slot1);
        Some(Self {
            value: (u & 0xffff_ffff) as u32,
            offset: ((u >> 32) & 0x1fff) as u32,
            counter: ((u >> 45) & 0x3) as u32,
            update: ((u >> 47) & 0x1) as u32,
            path: ((u >> 48) & 0x3f) as u8,
            profile_type: ((u >> 54) & 0x1f) as u8,
        })
    }

    pub fn decode(data: &Values) -> Result<Self, Error> {
        Ok(Self {
            value: integer(data, "PROLONG_VALUE", u32::MAX)?,
            offset: integer(data, "PROLONG_OFFSET", 8191)?,
            counter: integer(data, "PROLONG_CYCLIC_COUNTER", 0)?,
            update: integer(data, "PROLONG_UPDATE", 0)?,
            path: u8::try_from(integer(data, "PROLONG_PATH_INDEX", 0)?)
                .map_err(|_| Error::Numeric)?,
            profile_type: u8::try_from(integer(data, "PROLONG_PROFILE_TYPE", 31)?)
                .map_err(|_| Error::Numeric)?,
        })
    }

    pub fn classify(self) -> Option<(EventType, f64, u8)> {
        if self.profile_type != 16 {
            return None;
        }
        let kind = u8::try_from(self.value & 15).ok()?;
        let speed = self.value >> 4;
        if self.value > 0
            && self.value <= 511
            && kind == 7
            && self.offset == 0
            && speed > 1
            && speed <= 31
        {
            return Some((EventType::SpeedZone, f64::from((speed - 1) * 5), kind));
        }
        if self.offset == 0 || self.offset > 2500 {
            return None;
        }
        if self.value == 6 {
            return Some((EventType::Bump, 0., 6));
        }
        if self.value == 9 {
            return Some((EventType::SchoolZone, 30., 9));
        }
        if self.value == 0
            || self.value > 511
            || ![0, 1, 2].contains(&kind)
            || speed <= 1
            || speed > 31
        {
            return None;
        }
        Some((EventType::Camera, f64::from((speed - 1) * 5), kind))
    }
}

pub struct Segment {
    pub offset: u16,
    pub route: u8,
    pub path: u8,
    pub road: u8,
}

impl Segment {
    pub fn decode(data: &Values) -> Result<Self, Error> {
        let mut raw = 0u64;
        for index in 0..8 {
            let byte = data
                .get(format!("BYTE_{}", index + 1).as_str())
                .copied()
                .unwrap_or(0.)
                .to_u64()
                .ok_or(Error::Numeric)?;
            raw = raw.wrapping_add(byte << (index * 8));
        }
        Self::from_raw(raw)
    }

    fn from_raw(raw: u64) -> Result<Self, Error> {
        Ok(Self {
            offset: (raw & 0x1fff) as u16,
            route: u8::try_from((raw >> 22) & 3).map_err(|_| Error::Numeric)?,
            path: u8::try_from((raw >> 13) & 63).map_err(|_| Error::Numeric)?,
            road: u8::try_from((raw >> 24) & 7).map_err(|_| Error::Numeric)?,
        })
    }
}

impl Navigation {
    pub fn profile_on_active_path(&self, profile: Profile) -> bool {
        if profile.path == 63 {
            return false;
        }
        if let Some(route_path) = self.route_path {
            return profile.path == 0 || profile.path == route_path;
        }
        // On EV4/ccNC wrapped ADASIS (0x093), path_index=8 is the MPP mainline and
        // path_index>=9 are off-ramp/side-road branch sub-paths.
        if (self.ev4 || self.wrapped) && profile.path > 8 {
            return false;
        }
        true
    }

    pub fn profile_allowed(&self, kind: EventType, profile: Profile) -> bool {
        if self.mode == 0 {
            return false;
        }
        let route = self.mode == 3 || (self.mode == 2 && kind == EventType::Bump);
        if !route {
            return self.profile_on_active_path(profile);
        }
        self.route_state == 1 && self.route_path == Some(profile.path)
    }

    pub fn add_event(&mut self, kind: EventType, speed: f64, subtype: u8, offset: u32) {
        self.add_event_with_deferred(kind, speed, subtype, f64::from(offset), None);
    }

    pub fn add_event_with_deferred(
        &mut self,
        kind: EventType,
        speed: f64,
        subtype: u8,
        offset: f64,
        deferred_path: Option<u8>,
    ) {
        let alt_arch = self.is_alt_legacy_navi_arch();
        let adj_offset = if kind == EventType::Bump
            && alt_arch
            && offset >= f64::from(super::gv80::GV80_BUMP_FAR_OFFSET_THRESHOLD)
        {
            offset * super::gv80::GV80_BUMP_FAR_OFFSET_SCALE
        } else {
            offset
        };
        let target = self.total_distance + adj_offset;
        if let Some(event) = self.events.iter_mut().find(|event| {
            event.kind == kind
                && event.speed == speed
                && event.subtype == subtype
                && (event.target - target).abs() < 20.
        }) {
            if deferred_path.is_none() {
                event.deferred_path = None;
            }
            event.target = target;
            return;
        }
        if kind == EventType::Bump && alt_arch {
            self.gv80_record_bump_target(target);
        }
        self.events.push(Event {
            cancelled: false,
            id: self.next_event,
            kind,
            speed,
            subtype,
            target,
            deferred_path: if kind == EventType::Bump {
                deferred_path
            } else {
                None
            },
        });
        self.next_event += 1;
        self.events.sort_by(|a, b| a.target.total_cmp(&b.target));
        self.events.truncate(32);
    }

    pub fn update_segment_road_horizon(
        &mut self,
        segment: &Segment,
        reset: bool,
        path_changed: bool,
    ) {
        let road_class = segment.road;
        if reset {
            self.segment_road_horizon = if road_class != 7 {
                vec![(self.total_distance, road_class)]
            } else {
                Vec::new()
            };
            self.road_class = if road_class != 7 { road_class } else { 7 };
            return;
        }
        if path_changed {
            self.segment_road_horizon.clear();
            self.road_class = 7;
        }
        if road_class == 7 || i64::from(segment.offset) == super::gv80::POSITION_INVALID_OFFSET {
            return;
        }
        let start_distance = self.total_distance + f64::from(segment.offset);
        let mut cover = None;
        for &entry in &self.segment_road_horizon {
            if entry.0 <= self.total_distance {
                cover = Some(entry);
            }
        }
        let mut new_horizon: Vec<(f64, u8)> = self
            .segment_road_horizon
            .iter()
            .copied()
            .filter(|entry| (entry.0 - start_distance).abs() >= 15.0)
            .collect();
        if let Some(cover_entry) = cover {
            if cover_entry.0 < start_distance && !new_horizon.contains(&cover_entry) {
                new_horizon.push(cover_entry);
            }
        }
        new_horizon.push((start_distance, road_class));
        new_horizon.sort_by(|a, b| a.0.total_cmp(&b.0));
        let behind_count = new_horizon
            .iter()
            .filter(|entry| entry.0 <= self.total_distance)
            .count();
        if behind_count > 1 {
            new_horizon.drain(..behind_count - 1);
        }
        if new_horizon.len() > 32 {
            new_horizon.truncate(32);
        }
        self.segment_road_horizon = new_horizon;
    }

    pub fn sync_segment_road_class(&mut self) {
        let behind_count = self
            .segment_road_horizon
            .iter()
            .filter(|entry| entry.0 <= self.total_distance)
            .count();
        if behind_count == 0 {
            return;
        }
        if behind_count > 1 {
            self.segment_road_horizon.drain(..behind_count - 1);
        }
        self.road_class = self.segment_road_horizon[0].1;
    }

    pub fn current_segment_road_class(&self) -> u8 {
        let mut current = None;
        for &(start_distance, road_class) in &self.segment_road_horizon {
            if start_distance > self.total_distance {
                break;
            }
            current = Some(road_class);
        }
        current.unwrap_or(self.road_class)
    }

    /// The last real route frame of this update when padding came after it, with its own
    /// receive time. Never borrow a frame from an older update.
    fn segment_behind_padding(&self, input: &Input<'_>) -> Option<(u64, u64)> {
        let (last, earlier) = input.segment_batch.split_last()?;
        if last.0 != input.segment_timestamp {
            return None;
        }
        earlier
            .iter()
            .rev()
            .take_while(|(stamp, _)| *stamp > self.segment_timestamp && *stamp <= last.0)
            .find(|(_, raw)| *raw != [0xff; 8])
            .map(|(stamp, raw)| (*stamp, u64::from_le_bytes(*raw)))
    }

    pub fn update_route(&mut self, input: &Input<'_>) -> Result<(), Error> {
        if let Some(data) = input.segment {
            // Both legacy 0x4B9 and wrapped 0x099 send all-FF padding after sparse
            // route updates. Padding supplies no new route evidence and must not
            // renew the existing route timeout.
            let padding = (1..=8).all(|index| {
                data.get(format!("BYTE_{index}").as_str())
                    .copied()
                    .unwrap_or(0.)
                    == 255.
            });
            if input.segment_timestamp > 0 && !padding && !self.ev4 && !self.wrapped {
                self.segment_4b9_seen = true;
            }
            let sample = if input.segment_timestamp <= self.segment_timestamp {
                None
            } else if !padding {
                Some((input.segment_timestamp, Segment::decode(data)?, false))
            } else if self.mode == 2 {
                self.segment_behind_padding(input)
                    .map(|(stamp, raw)| Ok::<_, Error>((stamp, Segment::from_raw(raw)?, true)))
                    .transpose()?
            } else {
                None
            };
            if let Some((stamp, segment, recovered)) = sample {
                self.segment_timestamp = stamp;
                if recovered && !self.ev4 && !self.wrapped {
                    self.segment_4b9_seen = true;
                }
                let curve_age = i128::from(input.last_update) - i128::from(input.segment_timestamp);
                // Curve control only reads the latest frame.
                if !recovered
                    && input.segment_timestamp > 0
                    && (0..=super::curve::HDA_TIMEOUT_NS).contains(&curve_age)
                {
                    self.curve.apply_segment(&segment, input.segment_timestamp);
                }
                let previous = (self.route_state, self.route_path);
                self.route_state = segment.route;
                self.route_path = if [0, 1].contains(&segment.route) {
                    Some(segment.path)
                } else {
                    None
                };
                let path_changed = previous.1.zip(self.route_path).is_some_and(|(a, b)| a != b);
                self.update_segment_road_horizon(&segment, segment.route == 2, path_changed);
                if self.ev4 {
                    self.ev4_guidance
                        .road_segment(self.total_distance, &segment, path_changed);
                }
                if segment.route == 2 {
                    self.route_reset_timestamp = stamp;
                    self.clear_events_with(true);
                    self.clear_speed_zone();
                    self.clear_school();
                } else if self.mode >= 2
                    && (segment.route != 1 || (previous.0 == 1 && previous.1 != Some(segment.path)))
                {
                    self.clear_route_filtered();
                }
            }
        }
        let age = i128::from(input.last_update) - i128::from(self.segment_timestamp);
        let route_owned_by_4b5 = self.is_alt_legacy_navi_arch() && self.segment_4b5_active;
        if self.mode >= 2
            && self.route_state == 1
            && !route_owned_by_4b5
            && !(0..=2_000_000_000).contains(&age)
        {
            self.route_state = 0;
            self.route_path = None;
            self.clear_route_filtered();
        }
        // PV5 (source `navi_curve_segment_099`): 0x099 drives only the curve route state.
        if let Some(data) = input.curve_segment {
            let padding = (1..=8).all(|index| {
                data.get(format!("BYTE_{index}").as_str())
                    .copied()
                    .unwrap_or(0.)
                    == 255.
            });
            if input.segment_timestamp > self.curve.segment_timestamp && !padding {
                let segment = Segment::decode(data)?;
                self.curve.apply_segment(&segment, input.segment_timestamp);
            }
        }
        self.curve.expire_route(input.last_update);
        Ok(())
    }
}
