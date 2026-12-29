use super::{corner::Corner, Hyundai};
use crate::{base::Base, data::Data, integer_set::IntegerSet, Error};
use openpilot_can::Packet;

pub(super) const OPTIONAL_TRACK_WAIT_FRAMES: u32 = 3;
const MANDO_UPPER_WAIT_NS: u64 = 25_000_000;

impl Hyundai {
    fn update_optional_track_trigger(
        &mut self,
        mut vls_t: IntegerSet,
        now_ns: Option<u64>,
    ) -> bool {
        let lower_trigger = self.trigger_msg_tracks;
        let upper_start = self.radar_start_addr + self.radar_required_msg_count;
        let upper_trigger = self.radar_start_addr + self.radar_msg_count - 1;
        let states = &self
            .rcp_tracks
            .as_ref()
            .expect("front radar reader")
            .parser
            .states;
        if vls_t.contains(self.radar_start_addr) {
            if let Some(&scan_start_ns) = states[&self.radar_start_addr].timestamps.back() {
                self.updated_tracks.clear();
                // One delivery can include both the previous tail and this scan's start.
                vls_t.retain(|addr| {
                    states[&addr]
                        .timestamps
                        .back()
                        .is_some_and(|&t| t >= scan_start_ns)
                });
            }
        }
        let already_waiting = self.optional_tracks_wait > 0;
        if vls_t.contains(lower_trigger) && (already_waiting || self.optional_tracks_active) {
            self.updated_tracks.retain(|addr| addr < upper_start);
            self.optional_tracks_wait = 0;
        }
        if vls_t.contains(upper_trigger) {
            self.optional_tracks_active = true;
        }
        self.updated_tracks.merge(&vls_t);
        if !self.optional_tracks_active {
            return self.updated_tracks.contains(lower_trigger);
        }
        if !self.updated_tracks.contains(lower_trigger) {
            if vls_t.contains(upper_trigger) {
                self.updated_tracks.clear();
            }
            self.optional_tracks_wait = 0;
            return false;
        }
        if vls_t.contains(upper_trigger) {
            self.optional_tracks_wait = 0;
            return true;
        }
        if already_waiting && vls_t.contains(lower_trigger) {
            if vls_t.iter().any(|addr| addr >= upper_start) {
                self.optional_tracks_wait = 1;
                return false;
            }
            self.optional_tracks_active = false;
            return true;
        }
        self.optional_tracks_wait += 1;
        let timed_out = now_ns
            .zip(states[&lower_trigger].timestamps.back())
            .is_some_and(|(now, &lower_end)| now.saturating_sub(lower_end) >= MANDO_UPPER_WAIT_NS);
        if timed_out || self.optional_tracks_wait > OPTIONAL_TRACK_WAIT_FRAMES {
            self.optional_tracks_wait = 0;
            if !self.updated_tracks.iter().any(|addr| addr >= upper_start) {
                self.optional_tracks_active = false;
            }
            return true;
        }
        false
    }

    pub fn update(&mut self, base: &mut Base, packets: &[Packet]) -> Result<Option<Data>, Error> {
        base.frame += 1;
        if self.radar_off_can
            || (self.bosch.is_none()
                && self.rcp_tracks.is_none()
                && self.rcp_scc.is_none()
                && self.rcp_corner_objects.is_none()
                && self.rcp_corner_objects_180.is_none())
        {
            return Ok(base.fallback());
        }
        if let Some(reader) = &mut self.rcp_scc {
            reader.update(packets, &mut self.updated_scc)?;
        }
        let mut track_ready = if let Some(bosch) = self.bosch.as_mut() {
            bosch.update(base.v_ego, packets, || {
                let time = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
                time.tv_sec * 1_000_000_000 + time.tv_nsec
            })?
        } else {
            false
        };
        if self.radar_tracks {
            if let Some(reader) = &mut self.rcp_tracks {
                let vls_t = reader.parse(packets)?;
                if self.has_optional_tracks {
                    track_ready = self.update_optional_track_trigger(
                        vls_t,
                        packets.last().map(|packet| packet.mono_time),
                    );
                } else {
                    self.updated_tracks.merge(&vls_t);
                    track_ready = self.updated_tracks.contains(self.trigger_msg_tracks);
                }
            }
        }
        let mut corner_ready = false;
        if let Some(reader) = &mut self.rcp_corner_objects {
            reader.update(packets, &mut self.updated_corner_objects)?;
            corner_ready = if self.ev4_corner_published_ns.is_some() {
                reader
                    .parser
                    .successful_addresses()
                    .contains(&self.trigger_msg_corner_objects)
            } else {
                self.updated_corner_objects
                    .contains(self.trigger_msg_corner_objects)
            };
        }
        let mut corner_180_ready = false;
        if let Some(reader) = &mut self.rcp_corner_objects_180 {
            reader.update(packets, &mut self.updated_corner_objects_180)?;
            corner_180_ready = self
                .updated_corner_objects_180
                .contains(self.trigger_msg_corner_objects_180);
        }
        let scc_ready = (!self.radar_tracks || self.bosch.is_some())
            && base.frame.is_multiple_of(5)
            && self.rcp_scc.is_some();
        if track_ready && self.rcp_tracks.is_some() {
            self.update_front(base)?;
            self.updated_tracks.clear();
        }
        if corner_ready && self.ev4_corner_published_ns.is_none() {
            self.update_corner(base, Corner::Radar235, false)?;
            self.corner_object_missed_updates = 0;
            self.updated_corner_objects.clear();
        }
        if corner_180_ready {
            self.update_corner(base, Corner::Radar180, false)?;
            self.corner_object_180_missed_updates = 0;
            self.updated_corner_objects_180.clear();
        }
        let bosch_front_only = self.bosch.is_some() && self.radar_track_mode == 1;
        let publish_ready = if bosch_front_only {
            base.frame.is_multiple_of(5)
        } else if self.bosch.is_some() {
            scc_ready
        } else {
            track_ready || scc_ready
        };
        if !publish_ready {
            // Keep the identity handoff at corner-scan cadence, but compute
            // velocities only at the common front/SCC publication boundary.
            if self.ev4_corner_published_ns.is_some() && corner_ready {
                self.update_corner(base, Corner::Radar235, true)?;
            }
            return Ok(None);
        }
        if self.rcp_scc.is_some() {
            self.update_scc(base)?;
        }
        if self.ev4_corner_published_ns.is_some() {
            self.update_corner(base, Corner::Radar235, false)?;
        } else if self.rcp_corner_objects.is_some() {
            if !self.updated_corner_objects.is_empty() {
                self.update_corner(base, Corner::Radar235, false)?;
                self.corner_object_missed_updates = 0;
            } else {
                self.corner_object_missed_updates += 1;
                if self.corner_object_missed_updates > 10 {
                    self.clear_corner(base, Corner::Radar235)?;
                }
            }
        }
        if self.rcp_corner_objects_180.is_some() {
            if !self.updated_corner_objects_180.is_empty() {
                self.update_corner(base, Corner::Radar180, false)?;
                self.corner_object_180_missed_updates = 0;
            } else {
                self.corner_object_180_missed_updates += 1;
                if self.corner_object_180_missed_updates > 10 {
                    self.clear_corner(base, Corner::Radar180)?;
                }
            }
        }
        self.updated_scc.clear();
        self.updated_corner_objects.clear();
        self.updated_corner_objects_180.clear();
        self.updated_corner_objects_430.clear();
        let mut data = Data::default();
        data.errors.wrong_config = self.bosch.as_ref().is_some_and(|b| b.provider.wrong_config);
        let parser_error = (self.radar_tracks
            && self
                .rcp_tracks
                .as_mut()
                .is_some_and(|reader| !reader.parser.can_valid()))
            || (!bosch_front_only
                && !self.corner_objects_available
                && self
                    .rcp_scc
                    .as_mut()
                    .is_some_and(|reader| !reader.parser.can_valid()))
            || self
                .rcp_corner_objects
                .as_mut()
                .is_some_and(|reader| !reader.parser.can_valid())
            || self
                .rcp_corner_objects_180
                .as_mut()
                .is_some_and(|reader| !reader.parser.can_valid());
        data.errors.can_error =
            self.bosch.as_ref().is_some_and(|b| b.provider.can_error) || parser_error;
        data.points_present = true;
        data.points = base
            .pts
            .values()
            .filter(|point| point.measured)
            .cloned()
            .collect();
        Ok(Some(data))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        databases::Databases,
        decoder::{hyundai::Environment, Config},
        settings::Settings,
    };
    use openpilot_can::{packer::Packer, Frame};
    use std::{
        collections::{BTreeMap, BTreeSet},
        path::PathBuf,
    };

    struct TestSettings {
        tracks: i32,
        corner: i32,
    }

    impl Settings for TestSettings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(match key {
                "EnableRadarTracks" => self.tracks,
                "EnableCornerRadar" => self.corner,
                _ => 0,
            })
        }
    }

    fn dbc_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../opendbc_repo/opendbc/dbc")
    }

    fn make_mando() -> Result<(Hyundai, Base, Packer), Error> {
        let mut databases = Databases::new(dbc_dir());
        let mut clock = || 1_000_000_000_u64;
        let mut emit = |_: &str| {};
        let mut settings = TestSettings {
            tracks: 1,
            corner: 0,
        };
        let mut base = Base::new(0.1, 0.05)?;
        let config = Config {
            candidate: "HYUNDAI_SONATA".into(),
            brand: Some("hyundai".into()),
            delay: 0.1,
            period: 0.05,
            unavailable: false,
            flags: 0,
            ext_flags: 0,
            safety_count: 1,
        };
        let hyundai = Hyundai::new(
            &config,
            &mut base,
            Some("hyundai_kia_generic"),
            &mut Environment {
                databases: &mut databases,
                clock: &mut clock,
                emit: &mut emit,
                settings: &mut settings,
            },
        )?;
        let dbc = std::sync::Arc::clone(
            &hyundai
                .rcp_tracks
                .as_ref()
                .expect("mando tracks reader")
                .parser
                .dbc,
        );
        Ok((hyundai, base, Packer::new(dbc)))
    }

    fn pack_mando_track(
        packer: &mut Packer,
        addr: u32,
        long_dist: f64,
        rel_speed: f64,
        rel_accel: f64,
    ) -> Frame {
        let data = packer
            .pack_address(
                addr,
                &[
                    ("STATE", 3.0),
                    ("LONG_DIST", long_dist),
                    ("AZIMUTH", 0.0),
                    ("REL_SPEED", rel_speed),
                    ("REL_ACCEL", rel_accel),
                ],
                None,
            )
            .expect("pack mando track");
        Frame {
            address: addr,
            data,
            bus: 1,
        }
    }

    fn build_bank(start: u32, end: u32, active: &BTreeMap<u32, Frame>) -> Vec<Frame> {
        (start..end)
            .map(|addr| {
                active.get(&addr).cloned().unwrap_or(Frame {
                    address: addr,
                    data: vec![0u8; 8],
                    bus: 1,
                })
            })
            .collect()
    }

    fn packet(mono_time: u64, frames: Vec<Frame>) -> [Packet; 1] {
        [Packet { mono_time, frames }]
    }

    #[test]
    fn malformed_mando_tail_does_not_enable_upper_bank() -> Result<(), Error> {
        for size in [7, 9] {
            let (mut hyundai, mut base, mut packer) = make_mando()?;
            let mut tail = pack_mando_track(&mut packer, 0x53f, 25., -1., -0.5);
            tail.data.resize(size, 0);
            let mut bank = build_bank(0x500, 0x53f, &BTreeMap::new());
            bank.push(tail);
            let frame = hyundai
                .update(&mut base, &packet(1_000_000_000, bank))?
                .unwrap();
            assert!(!frame.errors.can_error && frame.points.is_empty());
            assert!(!hyundai.optional_tracks_active);
        }
        Ok(())
    }

    #[test]
    fn old_mando_tail_cannot_complete_the_next_scan() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let lower = build_bank(0x500, 0x520, &BTreeMap::new());
        let upper = build_bank(0x520, 0x540, &BTreeMap::new());
        let full = lower.iter().chain(&upper).cloned().collect();
        assert!(hyundai
            .update(&mut base, &packet(1_000_000_000, full))?
            .is_some());
        let old_tail = pack_mando_track(&mut packer, 0x53f, 25., -1., -0.5);
        let mixed = [
            Packet {
                mono_time: 1_010_000_000,
                frames: vec![old_tail],
            },
            Packet {
                mono_time: 1_050_000_000,
                frames: lower,
            },
        ];
        assert!(hyundai.update(&mut base, &mixed)?.is_none());
        let frame = hyundai
            .update(&mut base, &packet(1_060_000_000, upper))?
            .unwrap();
        assert!(!frame.errors.can_error && frame.points.is_empty());
        Ok(())
    }

    #[test]
    fn lost_mando_lower_slot_does_not_repeat_the_previous_track() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let point = pack_mando_track(&mut packer, 0x505, 25., -1., -0.5);
        let mut lower = build_bank(0x500, 0x520, &BTreeMap::from([(0x505, point)]));
        let frame = hyundai
            .update(&mut base, &packet(1_000_000_000, lower.clone()))?
            .unwrap();
        assert_eq!(frame.points[0].track_id, 37);
        lower.retain(|frame| frame.address != 0x505);
        let frame = hyundai
            .update(&mut base, &packet(1_050_000_000, lower))?
            .unwrap();
        assert!(!frame.errors.can_error && frame.points.is_empty());
        Ok(())
    }

    #[test]
    fn late_mando_update_flushes_missing_upper_bank_without_counting_calls() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let point = pack_mando_track(&mut packer, 0x52f, 25., -1., -0.5);
        let full = build_bank(0x500, 0x540, &BTreeMap::from([(0x52f, point)]));
        let lower = build_bank(0x500, 0x520, &BTreeMap::new());
        assert!(hyundai
            .update(&mut base, &packet(1_000_000_000, full))?
            .is_some());
        assert!(hyundai
            .update(&mut base, &packet(1_050_000_000, lower.clone()))?
            .is_none());
        let frame = hyundai
            .update(&mut base, &packet(1_080_000_000, Vec::new()))?
            .unwrap();
        assert!(!frame.errors.can_error && frame.points.is_empty());
        assert!(!hyundai.optional_tracks_active);
        assert!(hyundai
            .update(&mut base, &packet(1_100_000_000, lower))?
            .is_some());
        Ok(())
    }

    #[test]
    fn split_batch_64_slot_scan_publishes_atomically_on_upper_trigger() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        assert!(hyundai.has_optional_tracks);
        assert!(!hyundai.optional_tracks_active);

        let mut t_ns = 1_000_000_000_u64;
        let mut active = BTreeMap::new();
        active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 30.0, -2.0, -0.4));
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x540, &active)))?
            .expect("full scan publishes");
        assert!(!data.errors.can_error);
        assert!(hyundai.optional_tracks_active);
        let p = data.points.iter().find(|p| p.track_id == 79).expect("track 79");
        assert!(p.measured);
        assert!((p.d_rel - 30.0).abs() < 0.05);
        assert!((p.v_rel - (-2.0)).abs() < 0.05);

        // 2-batch split scan: 0x500..0x51F then 0x520..0x53F.
        t_ns += 50_000_000;
        let empty = BTreeMap::new();
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());
        t_ns += 10_000_000;
        active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 29.5, -2.2, -0.4));
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x520, 0x540, &active)))?
            .expect("upper bank completes 2-batch scan");
        assert!(!data.errors.can_error);
        let p = data.points.iter().find(|p| p.track_id == 79).expect("track 79");
        assert!((p.d_rel - 29.5).abs() < 0.05);
        assert!((p.v_rel - (-2.2)).abs() < 0.05);

        // 3-batch split scan: 0x500..0x51F -> 0x520..0x53C -> 0x53D..0x53F.
        t_ns += 40_000_000;
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());
        t_ns += 10_000_000;
        active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 29.0, -2.4, -0.4));
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x520, 0x53D, &active)))?
            .is_none());
        t_ns += 10_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x53D, 0x540, &empty)))?
            .expect("final tail completes 3-batch scan");
        assert!(!data.errors.can_error);
        let p = data.points.iter().find(|p| p.track_id == 79).expect("track 79");
        assert!((p.d_rel - 29.0).abs() < 0.05);
        assert!((p.v_rel - (-2.4)).abs() < 0.05);
        Ok(())
    }

    #[test]
    fn phase_drift_sequence_preserves_upper_bank_track_across_12_scans() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let patterns = [
            "same", "split2", "same", "split3", "split2", "split3", "same", "split2", "split3",
            "same", "split2", "split3",
        ];
        let mut t_ns = 1_000_000_000_u64;
        let empty = BTreeMap::new();
        for (scan_idx, pattern) in patterns.iter().enumerate() {
            let v_rel = -0.10 * scan_idx as f64;
            let d_rel = 40.0 - 0.05 * scan_idx as f64;
            let mut active = BTreeMap::new();
            active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, d_rel, v_rel, -2.0));
            let batches: Vec<Vec<Frame>> = match *pattern {
                "same" => vec![build_bank(0x500, 0x540, &active)],
                "split2" => vec![
                    build_bank(0x500, 0x520, &empty),
                    build_bank(0x520, 0x540, &active),
                ],
                _ => vec![
                    build_bank(0x500, 0x520, &empty),
                    build_bank(0x520, 0x53D, &active),
                    build_bank(0x53D, 0x540, &empty),
                ],
            };
            let mut outputs = Vec::new();
            for (b_idx, batch) in batches.into_iter().enumerate() {
                let batch_t = t_ns + b_idx as u64 * 10_000_000;
                if let Some(data) = hyundai.update(&mut base, &packet(batch_t, batch))? {
                    outputs.push(data);
                }
            }
            assert_eq!(outputs.len(), 1, "scan {scan_idx} ({pattern})");
            let data = &outputs[0];
            assert!(!data.errors.can_error);
            let p = data
                .points
                .iter()
                .find(|p| p.track_id == 79)
                .expect("track 79 must never drop during phase drift");
            assert!(p.measured);
            assert!((f64::from(p.d_rel) - d_rel).abs() < 0.06);
            assert!((f64::from(p.v_rel) - v_rel).abs() < 0.06);
            t_ns += 50_000_000;
        }
        Ok(())
    }

    #[test]
    fn mid_scan_startup_discards_orphan_tail_and_waits_for_upper_trigger() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let mut t_ns = 1_000_000_000_u64;
        let mut orphan = BTreeMap::new();
        orphan.insert(0x52D, pack_mando_track(&mut packer, 0x52D, 18.0, -1.0, -0.5));
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x525, 0x540, &orphan)))?
            .is_none());
        assert!(hyundai.optional_tracks_active);
        assert!(hyundai.updated_tracks.is_empty());

        let empty = BTreeMap::new();
        t_ns += 20_000_000;
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());

        t_ns += 10_000_000;
        let mut fresh = BTreeMap::new();
        fresh.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 32.0, -0.5, -0.5));
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x520, 0x540, &fresh)))?
            .expect("fresh scan publishes");
        assert!(!data.errors.can_error);
        let ids: BTreeSet<u64> = data.points.iter().map(|p| p.track_id).collect();
        assert!(ids.contains(&79));
        assert!(!ids.contains(&77));
        Ok(())
    }

    #[test]
    fn single_upper_slot_disappearance_expires_immediately() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let mut t_ns = 1_000_000_000_u64;
        let mut active = BTreeMap::new();
        active.insert(0x52D, pack_mando_track(&mut packer, 0x52D, 22.0, -1.0, -0.5));
        active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 35.0, -2.0, -0.5));
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x540, &active)))?
            .expect("initial scan publishes");
        let ids: BTreeSet<u64> = data.points.iter().map(|p| p.track_id).collect();
        assert!(ids.contains(&77) && ids.contains(&79));

        t_ns += 50_000_000;
        let empty = BTreeMap::new();
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());
        t_ns += 10_000_000;
        let mut next = BTreeMap::new();
        next.insert(0x52D, pack_mando_track(&mut packer, 0x52D, 22.0, -1.0, -0.5));
        let upper_without_52f: Vec<Frame> = build_bank(0x520, 0x540, &next)
            .into_iter()
            .filter(|f| f.address != 0x52F)
            .collect();
        let data = hyundai
            .update(&mut base, &packet(t_ns, upper_without_52f))?
            .expect("scan publishes without 0x52F");
        assert!(!data.errors.can_error);
        let ids: BTreeSet<u64> = data.points.iter().map(|p| p.track_id).collect();
        assert!(ids.contains(&77));
        assert!(!ids.contains(&79));
        Ok(())
    }

    #[test]
    fn single_dropped_upper_trigger_flushes_after_wait_and_keeps_active() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let mut t_ns = 1_000_000_000_u64;
        let mut active = BTreeMap::new();
        active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 28.0, -1.5, -0.5));
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x540, &active)))?
            .is_some());
        assert!(hyundai.optional_tracks_active);

        let empty = BTreeMap::new();
        t_ns += 50_000_000;
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());
        t_ns += 10_000_000;
        active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 27.5, -1.6, -0.5));
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x520, 0x53F, &active)))?
            .is_none());
        for _ in 0..(OPTIONAL_TRACK_WAIT_FRAMES - 2) {
            t_ns += 10_000_000;
            assert!(hyundai.update(&mut base, &packet(t_ns, vec![]))?.is_none());
        }
        t_ns += 10_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, vec![]))?
            .expect("flushes after wait timeout");
        assert!(!data.errors.can_error);
        assert!(hyundai.optional_tracks_active);
        let p = data.points.iter().find(|p| p.track_id == 79).expect("track 79");
        assert!((p.d_rel - 27.5).abs() < 0.05);

        // Next split scan still waits for 0x53F.
        t_ns += 20_000_000;
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());
        t_ns += 10_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x520, 0x540, &active)))?
            .expect("publishes on 0x53F");
        assert!(data.points.iter().any(|p| p.track_id == 79));
        Ok(())
    }

    #[test]
    fn full_upper_bank_stop_100hz_timeout_and_reactivation() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let mut t_ns = 1_000_000_000_u64;
        let mut active = BTreeMap::new();
        active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 24.0, -1.0, -0.5));
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x540, &active)))?
            .expect("initial 64-slot scan");
        assert!(data.points.iter().any(|p| p.track_id == 79));
        assert!(hyundai.optional_tracks_active);

        let empty = BTreeMap::new();
        t_ns += 50_000_000;
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());
        for _ in 0..(OPTIONAL_TRACK_WAIT_FRAMES - 1) {
            t_ns += 10_000_000;
            assert!(hyundai.update(&mut base, &packet(t_ns, vec![]))?.is_none());
        }
        t_ns += 10_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, vec![]))?
            .expect("timeout flushes and deactivates upper bank");
        assert!(!data.errors.can_error);
        assert!(data.points.iter().all(|p| p.track_id != 79));
        assert!(!hyundai.optional_tracks_active);

        // Subsequent 32-slot scan publishes immediately on 0x51F.
        t_ns += 20_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .expect("32-slot immediate publish");
        assert!(!data.errors.can_error);
        assert!(data.points.iter().all(|p| p.track_id != 79));

        // Auto-reactivates when 0x53F returns.
        t_ns += 50_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x540, &active)))?
            .expect("reactivates on 0x53F");
        assert!(hyundai.optional_tracks_active);
        assert!(data.points.iter().any(|p| p.track_id == 79));

        t_ns += 50_000_000;
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());
        t_ns += 10_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x520, 0x540, &active)))?
            .expect("split scan waits again after reactivation");
        assert!(data.points.iter().any(|p| p.track_id == 79));
        Ok(())
    }

    #[test]
    fn full_upper_bank_stop_20hz_back_to_back_and_reactivation() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let mut t_ns = 1_000_000_000_u64;
        let mut active = BTreeMap::new();
        active.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 26.0, -1.2, -0.5));
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x540, &active)))?
            .is_some());
        assert!(hyundai.optional_tracks_active);

        let empty = BTreeMap::new();
        t_ns += 50_000_000;
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .is_none());

        t_ns += 50_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .expect("second back-to-back lower-only call flushes");
        assert!(!data.errors.can_error);
        assert!(data.points.iter().all(|p| p.track_id != 79));
        assert!(!hyundai.optional_tracks_active);

        t_ns += 50_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x520, &empty)))?
            .expect("32-slot immediate publish");
        assert!(data.points.iter().all(|p| p.track_id != 79));

        t_ns += 50_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x540, &active)))?
            .expect("reactivates on 0x53F");
        assert!(hyundai.optional_tracks_active);
        assert!(data.points.iter().any(|p| p.track_id == 79));
        Ok(())
    }

    #[test]
    fn dropped_upper_trigger_20hz_strips_stale_upper_on_partial_next_scan() -> Result<(), Error> {
        let (mut hyundai, mut base, mut packer) = make_mando()?;
        let mut t_ns = 1_000_000_000_u64;
        let mut scan1 = BTreeMap::new();
        scan1.insert(0x52D, pack_mando_track(&mut packer, 0x52D, 20.0, -1.0, -0.5));
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x540, &scan1)))?
            .is_some());

        // Scan 2 drops 0x53F while delivering 0x52D.
        t_ns += 50_000_000;
        assert!(hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x500, 0x53F, &scan1)))?
            .is_none());
        assert_eq!(hyundai.optional_tracks_wait, 1);

        // Scan 3 delivers 0x500..0x530 with 0x52F present and 0x52D absent.
        t_ns += 50_000_000;
        let mut scan3 = BTreeMap::new();
        scan3.insert(0x52F, pack_mando_track(&mut packer, 0x52F, 30.0, -1.0, -0.5));
        let partial_scan3: Vec<Frame> = build_bank(0x500, 0x531, &scan3)
            .into_iter()
            .filter(|f| f.address != 0x52D)
            .collect();
        assert!(hyundai
            .update(&mut base, &packet(t_ns, partial_scan3))?
            .is_none());
        assert_eq!(hyundai.optional_tracks_wait, 1);
        assert!(!hyundai.updated_tracks.contains(0x52D));

        let empty = BTreeMap::new();
        t_ns += 10_000_000;
        let data = hyundai
            .update(&mut base, &packet(t_ns, build_bank(0x531, 0x540, &empty)))?
            .expect("scan 3 publishes on 0x53F");
        assert!(!data.errors.can_error);
        let ids: BTreeSet<u64> = data.points.iter().map(|p| p.track_id).collect();
        assert!(ids.contains(&79));
        assert!(!ids.contains(&77));
        Ok(())
    }

    #[test]
    fn non_optional_radars_keep_has_optional_tracks_false() -> Result<(), Error> {
        let mut databases = Databases::new(dbc_dir());
        let mut clock = || 1_000_000_000_u64;
        let mut emit = |_: &str| {};
        let mut settings = TestSettings {
            tracks: 1,
            corner: 0,
        };
        let cases = [
            ("KIA_SORENTO", 0_u32, 1_u32 << 15, "hyundai_kia_generic"),
            ("KIA_EV6", 8192, 1 << 7, "hyundai_canfd_generated"),
            ("KIA_EV6", 8192, 0, "hyundai_canfd_generated"),
            ("KIA_EV6", 8192, 1 << 11, "hyundai_canfd_generated"),
        ];
        for (candidate, flags, ext_flags, pt) in cases {
            let mut base = Base::new(0.1, 0.05)?;
            let config = Config {
                candidate: candidate.into(),
                brand: Some("hyundai".into()),
                delay: 0.1,
                period: 0.05,
                unavailable: false,
                flags,
                ext_flags,
                safety_count: 1,
            };
            let hyundai = Hyundai::new(
                &config,
                &mut base,
                Some(pt),
                &mut Environment {
                    databases: &mut databases,
                    clock: &mut clock,
                    emit: &mut emit,
                    settings: &mut settings,
                },
            )?;
            assert!(!hyundai.has_optional_tracks, "{candidate} flags={flags} ext={ext_flags}");
        }
        Ok(())
    }
}
