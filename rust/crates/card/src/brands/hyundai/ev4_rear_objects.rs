//! EV4 ECAN object list. Treat the radar as alive while 0x1DB..0x1DE, 0x1BA, and 0x36A stay fresh,
//! CRC/counter-valid, and free of status faults; require empty scans or a single consistently receding vehicle.
use openpilot_can::{
    ev4_driving::{ev4_rear_rel_vx_far_veto, ev4_rear_rel_vx_opening_veto},
    Packet,
};
use openpilot_control_policy::math::clip;

/// Nearest adjacent-lane rear/alongside object for display-only `ADRV_0x1ea` `LR`/`RR`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RearDisplay {
    pub distance: f64,
    pub lateral: f64,
    pub detect: f64,
}

const SATURATION_CLEAR_RADIUS_DM: i64 = 550;
const FAR_SAFE_MIN_GAP_DM: i32 = 280;
const FAR_SAFE_DISTANT_GAP_DM: i32 = 400;
const FAR_SAFE_REQUIRED: u8 = 5;
const FAR_SAFE_MAX: u8 = 6;
const EXIT_CARRYOVER_MIN_GAP_DM: i32 = 470;

#[derive(Default)]
pub(super) struct RearObjects {
    opening: [crate::rear_opening::RearOpening; 2],
    pending: u8,
    data: [[u8; 32]; 4],
    start: u64,
    stamp: u64,
    counter: Option<u8>,
    bsd_stamp: u64,
    bsd_counter: Option<u8>,
    bsd: u8,
    bsd_standby: bool,
    bsd_stage: [u8; 2],
    corner_stamp: u64,
    corner_counter: Option<u8>,
    corner: u8,
    count: [u8; 2],
    far_hist: [[(u64, i32); FAR_SAFE_MAX as usize]; 2],
    far_hist_len: [usize; 2],
    far_safe: [u8; 2],
    display: [Option<(f64, f64)>; 2],
}

fn checksum(addr: u32, data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for byte in data[2..]
        .iter()
        .copied()
        .chain(addr.to_le_bytes().into_iter().take(2))
    {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
        }
    }
    crc ^ match data.len() {
        16 => 0x041d,
        24 => 0x819d,
        _ => 0x9f5b,
    }
}

fn bits(data: &[u8; 32], bit: usize, width: usize) -> i32 {
    let i = bit / 8;
    let word = u32::from_le_bytes([data[i], data[i + 1], data[i + 2], 0]);
    ((word >> (bit % 8)) & ((1 << width) - 1)) as i32
}

impl RearObjects {
    fn clear_scan_only(&mut self) {
        self.pending = 0;
        self.start = 0;
        self.stamp = 0;
        self.counter = None;
        self.count = [0; 2];
        self.opening = Default::default();
        self.far_hist_len = [0; 2];
        self.far_safe = [0; 2];
    }

    pub(super) fn update(&mut self, packets: &[Packet]) {
        for p in packets {
            let now = p.mono_time;
            for f in &p.frames {
                let bsd = f.bus == 2 && f.address == 0x1ba;
                let corner = f.bus == 0 && f.address == 0x36a;
                if !corner && !bsd && (f.bus != 0 || !(0x1db..=0x1de).contains(&f.address)) {
                    continue;
                }
                let d = &f.data;
                if d.len()
                    != (if corner {
                        16
                    } else if bsd {
                        24
                    } else {
                        32
                    })
                    || now == 0
                    || checksum(f.address, d) != u16::from_le_bytes([d[0], d[1]])
                {
                    *self = Self::default();
                    continue;
                }
                if corner {
                    // An ECAN corner warning can veto a gap, never establish rear coverage.
                    if d[3] & !0x18 != 2
                        || self.corner_counter.is_some_and(|c| {
                            d[2] != c.wrapping_add(1)
                                || now <= self.corner_stamp
                                || now - self.corner_stamp > 100_000_000
                        })
                    {
                        *self = Self::default();
                        continue;
                    }
                    self.corner_stamp = now;
                    self.corner_counter = Some(d[2]);
                    self.corner = ((d[3] >> 4) & 1) | ((d[3] >> 2) & 2);
                    for s in 0..2 {
                        if self.corner & (1 << s) != 0 {
                            self.count[s] = 0;
                            self.opening[s].update(now, None);
                            self.far_hist_len[s] = 0;
                            self.far_safe[s] = 0;
                        }
                    }
                    continue;
                }
                if bsd {
                    let mode = d[3] & 63;
                    if !matches!(mode, 2 | 3)
                        || d[3] >> 6 > 2
                        || d[4] & 3 > 2
                        || d[8] != 3
                        || d[17] & 3 != 1
                        || d[23] != 15
                        || self.bsd_counter.is_some_and(|c| {
                            d[2] != c.wrapping_add(1)
                                || now <= self.bsd_stamp
                                || now - self.bsd_stamp > 100_000_000
                        })
                    {
                        *self = Self::default();
                        continue;
                    }
                    self.bsd_stamp = now;
                    self.bsd_counter = Some(d[2]);
                    self.bsd_standby = mode != 3;
                    self.bsd_stage = [d[3] >> 6, d[4] & 3];
                    let left_bsd = self.bsd_stage[0] > 0 || (d[4] & 0x04) != 0;
                    let right_bsd = self.bsd_stage[1] > 0 || (d[4] & 0x10) != 0;
                    self.bsd = u8::from(left_bsd) | (u8::from(right_bsd) << 1);
                    if self.bsd_standby {
                        self.count = [0; 2];
                        self.opening = Default::default();
                        self.far_hist_len = [0; 2];
                        self.far_safe = [0; 2];
                    } else {
                        for s in 0..2 {
                            if self.bsd & (1 << s) != 0 {
                                self.count[s] = 0;
                                self.opening[s].update(now, None);
                                self.far_hist_len[s] = 0;
                                self.far_safe[s] = 0;
                            }
                        }
                    }
                    continue;
                }
                let i = (f.address - 0x1db) as usize;
                if self.pending != 0 {
                    if now < self.start
                        || (self.pending & (1 << i) != 0
                            && self.counter == Some(d[2])
                            && now - self.start <= 25_000_000)
                    {
                        *self = Self::default();
                        continue;
                    }
                    if self.counter != Some(d[2]) || now - self.start > 25_000_000 {
                        // Abandon the incomplete prior scan without dropping this fresh frame.
                        self.clear_scan_only();
                        self.counter = Some(d[2]);
                        self.start = now;
                    }
                } else {
                    if self.counter.is_some_and(|prev| {
                        prev.wrapping_add(1) != d[2]
                            || !(65_000_000..=135_000_000).contains(&now.saturating_sub(self.stamp))
                    }) {
                        self.clear_scan_only();
                    }
                    self.counter = Some(d[2]);
                    self.start = now;
                }
                self.data[i].copy_from_slice(d);
                self.pending |= 1 << i;
                if self.pending == 15 {
                    self.complete(now);
                }
            }
        }
    }

    fn corner_fresh(&self, now: u64) -> bool {
        self.corner_stamp != 0 && now >= self.corner_stamp && now - self.corner_stamp <= 100_000_000
    }
    fn complete(&mut self, now: u64) {
        if self.bsd_stamp == 0 || now < self.bsd_stamp || now - self.bsd_stamp > 100_000_000 {
            *self = Self::default();
            return;
        }
        let (mut occupied, mut used) = (0u8, 0);
        let mut targets = [None; 2];
        let mut ambiguous = 0u8;
        let mut near_blocked = 0u8;
        let mut far_vel_blocked = 0u8;
        let mut far_nearest: [Option<i32>; 2] = [None, None];
        let mut max_sq: i64 = 0;
        let mut nearest: [Option<(i32, i32)>; 2] = [None, None];
        for d in &self.data {
            for (bit, vx_bit) in [(31, 64), (92, 115), (145, 168), (199, 222)] {
                let kind = bits(d, bit - 7, 7);
                let x = (bits(d, bit, 12) ^ 2048) - 2048;
                let y = (bits(d, bit + 12, 11) ^ 1024) - 1024;
                if (kind, x, y) == (0, 2047, 0) {
                    continue;
                }
                if !(33..=58).contains(&kind) || matches!(x, -2048 | 2047) || y.abs() >= 1023 {
                    *self = Self::default();
                    return;
                }
                let vx_raw = (bits(d, vx_bit, 11) ^ 1024) - 1024;
                used += 1;
                let sq = i64::from(x) * i64::from(x) + i64::from(y) * i64::from(y);
                if sq > max_sq {
                    max_sq = sq;
                }
                // Decimetres, positive forward/left. Block adjacent lane within -50..+12 m, ±5.5 m;
                // keep near centerline (x >= -4 m, |y| < 0.5 m) blocking both sides, skip same-lane trailing cars.
                let side = if y > 0 { 1 } else { 2 };
                // Align opening uniqueness with the monitored -50..+12 m box so
                // distant vehicles outside the box do not spuriously reset a receding track.
                if (-500..=120).contains(&x) && (5..=55).contains(&y.abs()) {
                    let idx = usize::from(y < 0);
                    if targets[idx].is_some() || x > -200 || !(20..=50).contains(&y.abs()) {
                        ambiguous |= side;
                    }
                    // Conservative fast-closing veto: never let a closing target confirm receding.
                    if ev4_rear_rel_vx_opening_veto(vx_raw) {
                        ambiguous |= side;
                    }
                    targets[idx] = Some((-x, y.abs()));
                } else if (-40..=120).contains(&x) && y.abs() < 5 {
                    ambiguous |= 3;
                }
                if (-500..=120).contains(&x) {
                    if y.abs() < 5 {
                        if x >= -40 {
                            occupied |= 3;
                            near_blocked |= 3;
                        }
                    } else if y.abs() <= 55 {
                        occupied |= side;
                    }
                }
                if (-800..=120).contains(&x) && (5..=55).contains(&y.abs()) {
                    let idx = usize::from(y < 0);
                    if x > -FAR_SAFE_MIN_GAP_DM {
                        near_blocked |= side;
                    } else {
                        let gap = -x;
                        if far_nearest[idx].is_none_or(|best| gap < best) {
                            far_nearest[idx] = Some(gap);
                        }
                        if ev4_rear_rel_vx_far_veto(vx_raw, gap) {
                            far_vel_blocked |= side;
                        }
                    }
                }
                // Display-only ADRV_0x1ea LR/RR candidate: -25..+2 m, 1.0..5.5 m adjacent lane.
                if (-250..=20).contains(&x) && (10..=55).contains(&y.abs()) {
                    let idx = usize::from(y < 0);
                    let dist = (-x).max(0);
                    if nearest[idx].is_none_or(|(best, _)| dist < best) {
                        nearest[idx] = Some((dist, y.abs()));
                    }
                }
            }
        }
        self.display = nearest.map(|item| {
            item.map(|(dist, lat)| {
                (
                    clip(f64::from(dist) / 10.0, 0.1, 25.0),
                    clip(f64::from(lat) / 10.0, 0.0, 6.3),
                )
            })
        });
        if used == 16 && max_sq < SATURATION_CLEAR_RADIUS_DM * SATURATION_CLEAR_RADIUS_DM {
            // Close-range saturated 16-slot scan can hide a 17th vehicle inside 50 m: block clearance.
            self.opening = Default::default();
            self.count = [0; 2];
            self.far_hist_len = [0; 2];
            self.far_safe = [0; 2];
            self.pending = 0;
            self.stamp = now;
            return;
        }
        let corner_fresh = self.corner_fresh(now);
        for (s, target) in targets.into_iter().enumerate() {
            let bit = 1 << s;
            let healthy = corner_fresh && !self.bsd_standby && (self.bsd | self.corner) & bit == 0;
            let was_exiting = self.opening[s].confirmed()
                && self.opening[s]
                    .latest_gap()
                    .is_some_and(|g| g >= EXIT_CARRYOVER_MIN_GAP_DM);
            let valid = healthy && (ambiguous & bit) == 0;
            self.opening[s].update(now, if valid { target } else { None });
            self.count[s] = if healthy && (occupied & bit) == 0 {
                if was_exiting {
                    21
                } else {
                    (self.count[s] + 1).min(21)
                }
            } else {
                0
            };
            if !healthy || ((near_blocked | far_vel_blocked) & bit) != 0 {
                self.far_hist_len[s] = 0;
                self.far_safe[s] = 0;
            } else if let Some(gap) = far_nearest[s] {
                let len = self.far_hist_len[s];
                if len > 0 {
                    let (prev_t, prev_g) = self.far_hist[s][len - 1];
                    if !(65_000_000..=135_000_000).contains(&now.saturating_sub(prev_t))
                        || gap < prev_g - 15
                    {
                        self.far_hist_len[s] = 0;
                        self.far_safe[s] = 0;
                    }
                }
                let len = self.far_hist_len[s];
                if len == FAR_SAFE_MAX as usize {
                    self.far_hist[s].copy_within(1.., 0);
                    self.far_hist[s][FAR_SAFE_MAX as usize - 1] = (now, gap);
                } else {
                    self.far_hist[s][len] = (now, gap);
                    self.far_hist_len[s] = len + 1;
                }
                if self.far_hist_len[s] >= FAR_SAFE_REQUIRED as usize {
                    let (old_t, old_g) = self.far_hist[s][0];
                    let dt_s = now.saturating_sub(old_t) as f64 * 1e-9;
                    if dt_s >= 0.35 {
                        let v_close = f64::from(old_g - gap) / 10.0 / dt_s;
                        let gap_m = f64::from(gap) / 10.0;
                        let safe = (v_close <= 1.0 && gap_m >= f64::from(FAR_SAFE_MIN_GAP_DM) / 10.0)
                            || (v_close <= 6.0
                                && gap_m >= f64::from(FAR_SAFE_DISTANT_GAP_DM) / 10.0
                                && gap_m >= 6.5 * v_close
                                && gap_m - 3.0 * v_close >= 25.0);
                        self.far_safe[s] = if safe {
                            (self.far_safe[s] + 1).min(FAR_SAFE_MAX)
                        } else {
                            0
                        };
                    } else {
                        self.far_safe[s] = 0;
                    }
                } else {
                    self.far_safe[s] = 0;
                }
            } else {
                self.far_hist_len[s] = 0;
                self.far_safe[s] = (self.far_safe[s] + 1).min(FAR_SAFE_MAX);
            }
        }
        self.pending = 0;
        self.stamp = now;
    }
    fn inputs_fresh(&self, now: u64) -> bool {
        self.pending == 0
            && self.corner_fresh(now)
            && self.stamp != 0
            && now >= self.stamp
            && now - self.stamp <= 150_000_000
            && self.bsd_stamp != 0
            && now >= self.bsd_stamp
            && now - self.bsd_stamp <= 100_000_000
    }

    /// Observation only, distinct from the directional permission mask.
    pub(super) fn observation_time(&self, now: u64) -> u64 {
        if self.inputs_fresh(now) {
            self.stamp.min(self.corner_stamp).min(self.bsd_stamp)
        } else {
            0
        }
    }
    pub(super) fn left_diagnostic(&self, now: u64) -> u8 {
        if !self.inputs_fresh(now) {
            1
        } else if self.corner & 1 != 0 {
            2
        } else if self.bsd & 1 != 0 {
            3
        } else if self.bsd_standby || (self.count[0] != 21 && !self.opening[0].confirmed()) {
            4
        } else if self.mask(now) & 1 == 0 {
            5
        } else {
            6
        }
    }
    pub(super) fn mask(&self, now: u64) -> u8 {
        if !self.inputs_fresh(now) || self.bsd_standby {
            return 0;
        }
        let mut mask = 0;
        for s in 0..2 {
            if self.count[s] == 21 || self.opening[s].confirmed() {
                mask |= 1 << s;
            }
        }
        mask
    }

    /// Directional clearance for HDA-on 25 m display saturation using true ECAN range and closing rate.
    pub(super) fn far_safe_mask(&self, now: u64) -> u8 {
        if !self.inputs_fresh(now) || self.bsd_standby {
            return 0;
        }
        let mut mask = 0;
        for s in 0..2 {
            if self.far_safe[s] >= FAR_SAFE_REQUIRED {
                mask |= 1 << s;
            }
        }
        mask
    }

    /// Display-only rear adjacent cars for EV4 `ADRV_0x1ea` when stock slots are empty.
    pub(super) fn display_targets(&self, now: u64) -> [Option<RearDisplay>; 2] {
        let fresh = self.pending == 0
            && self.stamp != 0
            && now >= self.stamp
            && now - self.stamp <= 150_000_000
            && self.bsd_stamp != 0
            && now >= self.bsd_stamp
            && now - self.bsd_stamp <= 100_000_000;
        if !fresh {
            return [None, None];
        }
        [0, 1].map(|idx| {
            self.display[idx].map(|(distance, lateral)| RearDisplay {
                distance,
                lateral,
                detect: if self.bsd_stage[idx] >= 2 { 2.0 } else { 1.0 },
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_can::Frame;

    #[test]
    fn captured_list_checksum_and_signed_positions() {
        // Recorded ECAN list, approaching from left rear.
        let data = [
            0x2e, 0x13, 0x80, 0xaa, 0x97, 0x0f, 0x01, 0x00, 0x39, 0x10, 0x40, 0x95, 0x0c, 0xff,
            0xe7, 0x3f, 0x02, 0x8c, 0x3e, 0x22, 0xfe, 0xfd, 0x17, 0x00, 0x2a, 0x9d, 0x10, 0x00,
            0xff, 0x09, 0, 0,
        ];
        assert_eq!(checksum(0x1db, &data), 0x132e);
        assert_eq!((bits(&data, 31, 12) ^ 2048) - 2048, -209);
        assert_eq!((bits(&data, 43, 11) ^ 1024) - 1024, 33);
    }

    #[test]
    fn partial_duplicate_and_bad_crc_revoke_a_clear_window() {
        let t = 20_000_000_000;
        for corrupt in [false, true] {
            let mut state = RearObjects {
                stamp: t - 100_000_000,
                bsd_stamp: t,
                corner_stamp: t,
                count: [21, 21],
                ..Default::default()
            };
            assert_eq!(state.mask(t), 3);
            assert_eq!(state.mask(t + 151_000_000), 0);
            let mut data = vec![0; 32];
            let crc = checksum(0x1db, &data) ^ u16::from(corrupt);
            data[..2].copy_from_slice(&crc.to_le_bytes());
            let packet = Packet {
                mono_time: t,
                frames: vec![Frame {
                    address: 0x1db,
                    bus: 0,
                    data,
                }],
            };
            state.update(std::slice::from_ref(&packet));
            assert_eq!(state.mask(t), 0);
            state.update(&[packet]);
            assert_eq!(state.count, [0; 2]);
        }
    }

    #[test]
    fn corner_flag_interrupts_only_its_side_and_bad_counter_revokes_both() {
        let t = 20_000_000_000;
        for (flags, expected) in [(2, 3), (18, 2), (10, 1), (26, 0), (0, 0)] {
            let mut state = RearObjects {
                stamp: t,
                bsd_stamp: t,
                corner_stamp: t,
                corner_counter: Some(255),
                count: [21; 2],
                ..Default::default()
            };
            let mut data = vec![0; 16];
            data[3] = flags;
            let crc = checksum(0x36a, &data);
            data[..2].copy_from_slice(&crc.to_le_bytes());
            let mut packet = Packet {
                mono_time: t + 50_000_000,
                frames: vec![Frame {
                    address: 0x36a,
                    bus: 0,
                    data,
                }],
            };
            state.update(std::slice::from_ref(&packet));
            assert_eq!(state.mask(packet.mono_time), expected);
            packet.mono_time += 10_000_000;
            state.update(&[packet]);
            assert_eq!(state.mask(t + 60_000_000), 0);
        }
    }

    #[test]
    fn stage2_bsd_and_full_scan_veto() {
        let t = 120_000_000_000;
        let mut state = RearObjects {
            stamp: t - 50_000_000,
            bsd_stamp: t - 50_000_000,
            corner_stamp: t,
            bsd_counter: Some(10),
            count: [21, 21],
            ..Default::default()
        };
        assert_eq!(state.mask(t), 3);
        let mut bsd = vec![0u8; 24];
        bsd[2] = 11;
        bsd[3] = 3;
        bsd[4] = 2; // INDICATOR_RIGHT_TWO = 2 (Stage 2 warning)
        bsd[8] = 3;
        bsd[17] = 1;
        bsd[23] = 15;
        let crc = checksum(0x1ba, &bsd);
        bsd[..2].copy_from_slice(&crc.to_le_bytes());
        state.update(&[Packet {
            mono_time: t,
            frames: vec![Frame {
                address: 0x1ba,
                bus: 2,
                data: bsd,
            }],
        }]);
        assert_eq!(state.mask(t), 1);
        // Full 16-slot scan clears both sides.
        let mut frames = Vec::with_capacity(4);
        let mut idx = 0u128;
        for addr in 0x1db..=0x1de {
            let mut z: u128 = 1 << 16;
            let mut z_hi: u128 = 0;
            for bit in [31u32, 92, 145, 199] {
                let mut set_bits = |shift: u32, width: u32, val: u128| {
                    let mask = (1u128 << width) - 1;
                    let v = val & mask;
                    if shift < 128 {
                        z |= v << shift;
                        if shift + width > 128 {
                            z_hi |= v >> (128 - shift);
                        }
                    } else {
                        z_hi |= v << (shift - 128);
                    }
                };
                set_bits(bit - 7, 7, 42);
                set_bits(bit, 12, 300 + idx * 10);
                set_bits(bit + 12, 11, 0);
                idx += 1;
            }
            let mut data = [0u8; 32];
            data[..16].copy_from_slice(&z.to_le_bytes());
            data[16..32].copy_from_slice(&z_hi.to_le_bytes());
            let crc = checksum(addr, &data);
            data[..2].copy_from_slice(&crc.to_le_bytes());
            frames.push(Frame {
                address: addr,
                bus: 0,
                data: data.to_vec(),
            });
        }
        let t2 = t + 50_000_000;
        state.update(&[Packet {
            mono_time: t2,
            frames,
        }]);
        assert_eq!(state.count, [0, 0]);
        assert_eq!(state.stamp, t2);
        assert_eq!(state.mask(t2), 0);
    }

    #[test]
    fn diagnostics_report_freshness_corner_and_bsd_states() {
        let t = 5_000_000_000;
        let mut state = RearObjects {
            stamp: t,
            bsd_stamp: t,
            corner_stamp: t,
            count: [21, 21],
            ..Default::default()
        };
        assert_eq!(state.left_diagnostic(t), 6);
        assert_eq!(state.observation_time(t), t);
        assert_eq!(state.observation_time(t - 1), 0);
        assert_eq!(state.observation_time(t + 100_000_001), 0);
        state.stamp = t - 1;
        assert_eq!(state.observation_time(t), t - 1);
        state.stamp = t;
        assert_eq!(state.mask(t), 3);
        assert_eq!(state.left_diagnostic(t + 100_000_001), 1);
        state.corner = 1;
        assert_eq!(state.left_diagnostic(t), 2);
        state.corner = 0;
        state.bsd = 1;
        assert_eq!(state.left_diagnostic(t), 3);
        state.bsd = 0;
        state.count[0] = 0;
        assert_eq!(state.left_diagnostic(t), 4);
        assert_eq!(state.mask(t), 2);
    }

    #[test]
    fn healthy_radar_clears_on_empty_road_and_keeps_adjacent_vetoes() {
        let make_scan = |objs: &[(i32, i32)], ctr: u8, t: u64| {
            let mut frames = Vec::with_capacity(4);
            let mut idx = 0;
            for addr in 0x1db..=0x1de {
                let mut z: u128 = u128::from(ctr) << 16;
                let mut z_hi: u128 = 0;
                for bit in [31u32, 92, 145, 199] {
                    let mut set_bits = |shift: u32, width: u32, val: u128| {
                        let mask = (1u128 << width) - 1;
                        let v = val & mask;
                        if shift < 128 {
                            z |= v << shift;
                            if shift + width > 128 {
                                z_hi |= v >> (128 - shift);
                            }
                        } else {
                            z_hi |= v << (shift - 128);
                        }
                    };
                    if idx < objs.len() {
                        let (x, y) = objs[idx];
                        set_bits(bit - 7, 7, 42);
                        set_bits(bit, 12, (x & 4095) as u128);
                        set_bits(bit + 12, 11, (y & 2047) as u128);
                    } else {
                        set_bits(bit, 12, 2047);
                    }
                    idx += 1;
                }
                let mut data = [0u8; 32];
                data[..16].copy_from_slice(&z.to_le_bytes());
                data[16..32].copy_from_slice(&z_hi.to_le_bytes());
                let crc = checksum(addr, &data);
                data[..2].copy_from_slice(&crc.to_le_bytes());
                frames.push(Frame {
                    address: addr,
                    bus: 0,
                    data: data.to_vec(),
                });
            }
            Packet {
                mono_time: t,
                frames,
            }
        };
        // Completely empty road clears both sides after 21 fresh scans (no witness or moving lead required).
        let mut t = 10_000_000_000u64;
        let mut state = RearObjects {
            bsd_stamp: t,
            corner_stamp: t,
            corner: 0,
            ..Default::default()
        };
        for i in 0..21u8 {
            t += 100_000_000;
            state.bsd_stamp = t;
            state.corner_stamp = t;
            state.update(&[make_scan(&[], i, t)]);
        }
        assert_eq!(state.mask(t), 3);
        // Same-lane trailing car (-35 m, +0.2 m) and -90 m stay clear.
        t += 100_000_000;
        state.bsd_stamp = t;
        state.corner_stamp = t;
        state.update(&[make_scan(&[(-350, 2), (-900, -34)], 21, t)]);
        assert_eq!(state.mask(t), 3);
        // -45 m blocks right only, -3 m centerline blocks both.
        t += 100_000_000;
        state.bsd_stamp = t;
        state.corner_stamp = t;
        state.update(&[make_scan(&[(-450, -34)], 22, t)]);
        assert_eq!(state.mask(t), 1);
        t += 100_000_000;
        state.bsd_stamp = t;
        state.corner_stamp = t;
        state.update(&[make_scan(&[(-30, 2)], 23, t)]);
        assert_eq!(state.mask(t), 0);
    }

    #[test]
    fn display_targets_pick_nearest_adjacent_rear_cars_and_follow_bsd_stage2() {
        let make_scan = |objs: &[(i32, i32)], ctr: u8, t: u64| {
            let mut frames = Vec::with_capacity(4);
            let mut idx = 0;
            for addr in 0x1db..=0x1de {
                let mut z: u128 = u128::from(ctr) << 16;
                let mut z_hi: u128 = 0;
                for bit in [31u32, 92, 145, 199] {
                    let mut set_bits = |shift: u32, width: u32, val: u128| {
                        let mask = (1u128 << width) - 1;
                        let v = val & mask;
                        if shift < 128 {
                            z |= v << shift;
                            if shift + width > 128 {
                                z_hi |= v >> (128 - shift);
                            }
                        } else {
                            z_hi |= v << (shift - 128);
                        }
                    };
                    if idx < objs.len() {
                        let (x, y) = objs[idx];
                        set_bits(bit - 7, 7, 42);
                        set_bits(bit, 12, (x & 4095) as u128);
                        set_bits(bit + 12, 11, (y & 2047) as u128);
                    } else {
                        set_bits(bit, 12, 2047);
                    }
                    idx += 1;
                }
                let mut data = [0u8; 32];
                data[..16].copy_from_slice(&z.to_le_bytes());
                data[16..32].copy_from_slice(&z_hi.to_le_bytes());
                let crc = checksum(addr, &data);
                data[..2].copy_from_slice(&crc.to_le_bytes());
                frames.push(Frame {
                    address: addr,
                    bus: 0,
                    data: data.to_vec(),
                });
            }
            Packet {
                mono_time: t,
                frames,
            }
        };
        let t = 50_000_000_000u64;
        let mut state = RearObjects {
            bsd_stamp: t,
            bsd_stage: [1, 2],
            ..Default::default()
        };
        // Ignore same-lane (-10 m, 0.3 m), too far (-26 m), too far ahead (+3 m), and outer lane (-10 m, 6.5 m).
        state.update(&[make_scan(
            &[
                (-100, 3),
                (-260, 35),
                (30, -35),
                (-100, 65),
                (-180, 36),
                (-90, 34),
                (-140, -38),
                (-210, -32),
            ],
            0,
            t,
        )]);
        let targets = state.display_targets(t);
        assert_eq!(
            targets[0],
            Some(RearDisplay {
                distance: 9.0,
                lateral: 3.4,
                detect: 1.0,
            })
        );
        assert_eq!(
            targets[1],
            Some(RearDisplay {
                distance: 14.0,
                lateral: 3.8,
                detect: 2.0,
            })
        );
        // Stale scan clears display targets.
        assert_eq!(state.display_targets(t + 151_000_000), [None, None]);
    }

    fn make_full_step(objs: &[(i32, i32)], i: u8, t: u64, bsd_mode: u8, drop_first: bool) -> Vec<Packet> {
        let mut out = Vec::with_capacity(3);
        for k in 0..2u8 {
            let ct = t - u64::from(1 - k) * 50_000_000;
            let ctr = 250u8.wrapping_add(i.wrapping_mul(2)).wrapping_add(k);
            let mut bsd = [
                0, 0, ctr, bsd_mode, 0x80, 0, 0, 0x88, 3, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 15,
            ];
            let bcrc = checksum(0x1ba, &bsd);
            bsd[..2].copy_from_slice(&bcrc.to_le_bytes());
            let mut corner = [0u8; 16];
            corner[2] = ctr;
            corner[3] = 2;
            let ccrc = checksum(0x36a, &corner);
            corner[..2].copy_from_slice(&ccrc.to_le_bytes());
            out.push(Packet {
                mono_time: ct,
                frames: vec![
                    Frame { address: 0x1ba, bus: 2, data: bsd.to_vec() },
                    Frame { address: 0x36a, bus: 0, data: corner.to_vec() },
                ],
            });
        }
        let mut frames = Vec::with_capacity(4);
        let mut idx = 0;
        for addr in 0x1db..=0x1de {
            let mut z: u128 = u128::from(250u8.wrapping_add(i)) << 16;
            let mut z_hi: u128 = 0;
            for bit in [31u32, 92, 145, 199] {
                let mut set_bits = |shift: u32, width: u32, val: u128| {
                    let mask = (1u128 << width) - 1;
                    let v = val & mask;
                    if shift < 128 {
                        z |= v << shift;
                        if shift + width > 128 {
                            z_hi |= v >> (128 - shift);
                        }
                    } else {
                        z_hi |= v << (shift - 128);
                    }
                };
                if idx < objs.len() {
                    let (x, y) = objs[idx];
                    set_bits(bit - 7, 7, 42);
                    set_bits(bit, 12, (x & 4095) as u128);
                    set_bits(bit + 12, 11, (y & 2047) as u128);
                } else {
                    set_bits(bit, 12, 2047);
                }
                idx += 1;
            }
            let mut data = [0u8; 32];
            data[..16].copy_from_slice(&z.to_le_bytes());
            data[16..32].copy_from_slice(&z_hi.to_le_bytes());
            let crc = checksum(addr, &data);
            data[..2].copy_from_slice(&crc.to_le_bytes());
            frames.push(Frame { address: addr, bus: 0, data: data.to_vec() });
        }
        if drop_first {
            frames.remove(0);
        }
        out.push(Packet { mono_time: t, frames });
        out
    }

    #[test]
    fn incomplete_scan_and_low_speed_bsd_recover_without_livelock() {
        let mut state = RearObjects::default();
        let mut t = 10_000_000_000u64;
        for i in 0..21u8 {
            t += 100_000_000;
            state.update(&make_full_step(&[], i, t, 3, false));
        }
        assert_eq!(state.mask(t), 3);
        // Drop 0x1DB on one scan -> leaves pending 0b1110, immediately revoking clearance.
        t += 100_000_000;
        state.update(&make_full_step(&[], 21, t, 3, true));
        assert_eq!(state.mask(t), 0);
        assert_eq!(state.left_diagnostic(t), 1);
        // Next complete scans must recover cleanly rather than livelocking on 0b1110.
        for i in 22..43u8 {
            t += 100_000_000;
            state.update(&make_full_step(&[], i, t, 3, false));
        }
        assert_eq!(state.mask(t), 3);
        // Low-speed 0x1BA standby (mode 2) stays fail-closed and recovers when returning to mode 3.
        for i in 43..47u8 {
            t += 100_000_000;
            state.update(&make_full_step(&[], i, t, 2, false));
            assert_eq!(state.mask(t), 0);
            assert_eq!(state.far_safe_mask(t), 0);
            assert_eq!(state.left_diagnostic(t), 4);
        }
        for i in 47..68u8 {
            t += 100_000_000;
            state.update(&make_full_step(&[], i, t, 3, false));
        }
        assert_eq!(state.mask(t), 3);
    }

    #[test]
    fn far_saturation_distant_second_car_and_hda_far_safe_mask() {
        let mut state = RearObjects::default();
        let mut t = 10_000_000_000u64;
        for i in 0..21u8 {
            t += 100_000_000;
            state.update(&make_full_step(&[], i, t, 3, false));
        }
        assert_eq!(state.mask(t), 3);
        // 16 distant objects extending to 85 m do not wipe clearance.
        let far16: Vec<(i32, i32)> = (0..16).map(|k| (250 + k * 40, if k % 2 == 0 { -80 } else { 80 })).collect();
        t += 100_000_000;
        state.update(&make_full_step(&far16, 21, t, 3, false));
        assert_eq!(state.mask(t), 3);

        // Receding target -28..-48 m with a 2nd car outside -50 m confirms and carries clean exit.
        let mut s2 = RearObjects::default();
        t = 10_000_000_000;
        for i in 0..21u8 {
            t += 100_000_000;
            s2.update(&make_full_step(&[(-280 - i32::from(i) * 10, 34), (-600 - i32::from(i) * 5, 25)], i, t, 3, false));
            assert_eq!(s2.mask(t) & 1 != 0, i == 20);
        }
        t += 100_000_000;
        s2.update(&make_full_step(&[(-520, 34)], 21, t, 3, false));
        assert_ne!(s2.mask(t) & 1, 0);

        // HDA-on far_safe_mask: -32 m closing at +0.5 m/s clears; closer than 28 m or fast approach stays blocked.
        let mut s3 = RearObjects::default();
        t = 10_000_000_000;
        for i in 0..9u8 {
            t += 100_000_000;
            s3.update(&make_full_step(&[(-325 + i32::from(i / 2), -33)], i, t, 3, false));
            assert_eq!(s3.far_safe_mask(t) & 2 != 0, i == 8);
        }
        t += 100_000_000;
        s3.update(&make_full_step(&[(-260, -33)], 9, t, 3, false));
        assert_eq!(s3.far_safe_mask(t) & 2, 0);

        let mut s4 = RearObjects::default();
        t = 10_000_000_000;
        for i in 0..12u8 {
            t += 100_000_000;
            s4.update(&make_full_step(&[(-640 + i32::from(i) * 12, -33)], i, t, 3, false));
        }
        assert_eq!(s4.far_safe_mask(t) & 2, 0);
    }
}
