//! Passive CRC16-validated EV4 driving signals and telemetry receiver.
//!
//! Mirrors `opendbc/car/hyundai/ev4_driving_signals.py` bit-for-bit. Observes raw
//! CAN packets directly (bus 0 ECAN and bus 1 ACAN) without touching `Parser`'s
//! required messages, bus timeouts, or CAN validity.

use crate::{checksum::hyundai_canfd_checksum, Packet};
use std::collections::BTreeMap;

pub const FAST_MAX_AGE_NS: u64 = 150_000_000;
pub const MED_MAX_AGE_NS: u64 = 600_000_000;
pub const SLOW_MAX_AGE_NS: u64 = 2_500_000_000;
pub const PACK_POWER_SKEW_NS: u64 = 300_000_000;
pub const LANE_HEADING_UNAVAILABLE: u16 = 4094;

fn bus0_expected_len(addr: u32) -> Option<usize> {
    match addr {
        0x035 | 0x04A | 0x060 | 0x1F5 | 0x1FA | 0x235 | 0x2B0 | 0x2B5 | 0x2FA | 0x33A | 0x357
        | 0x360 | 0x4FA => Some(32),
        0x1F0 | 0x363 | 0x41C => Some(16),
        _ => None,
    }
}

fn bus1_expected_len(addr: u32) -> Option<usize> {
    match addr {
        0x360..=0x364 => Some(32),
        _ => None,
    }
}

#[inline]
fn signed(raw: u32, bits: u32) -> i32 {
    let sign = 1u32 << (bits - 1);
    ((raw ^ sign) as i32).wrapping_sub(sign as i32)
}

#[inline]
fn fresh(stamp: u64, now: u64, max_age_ns: u64) -> bool {
    stamp > 0 && now >= stamp && now - stamp <= max_age_ns
}

#[inline]
fn u16_le(d: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([d[i], d[i + 1]])
}

#[inline]
fn i16_le(d: &[u8], i: usize) -> i16 {
    i16::from_le_bytes([d[i], d[i + 1]])
}

#[inline]
fn u32_le(d: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]])
}

#[inline]
fn valid_shift_position(shift: u8) -> bool {
    matches!(shift, 0 | 5 | 6 | 7)
}

#[inline]
fn valid_map_speed_code(spc: u8) -> bool {
    matches!(spc, 7 | 9 | 11 | 13 | 15 | 17 | 19 | 21 | 23)
}

/// Return EV4 bus-1 `0x235..=0x248` 8-bit `TRACK_ID` (byte 5), or `None` if empty/malformed.
pub fn ev4_corner_track_id(data: &[u8]) -> Option<u8> {
    if data.len() != 32 {
        return None;
    }
    let tid = data[5];
    (tid != 0).then_some(tid)
}

/// Resolve EV4 `0x035` gear during GT Virtual Gear Shift (VGS) and park init.
///
/// Returns `(resolved_gear, gear_step)`:
/// - During VGS (stages 1..=6), byte 24 becomes 12 (`12 & 7 == 4`, unmapped) while
///   `SHIFT_POSITION` (`byte 4 & 7`) stays 5 (`D`).
/// - During park init (`byte 24 == 9`), `SHIFT_POSITION` stays 0 (`P`).
pub fn ev4_virtual_gear_override(data: &[u8], raw_gear: i32) -> (i32, i16) {
    if data.len() != 32 {
        return (raw_gear, 0);
    }
    let b24 = data[24];
    let shift = data[4] & 7;
    let vgear = data[31] & 7;
    let mut gear = raw_gear;
    if b24 == 12 && shift == 5 && (1..=6).contains(&vgear) {
        gear = 5;
    } else if b24 == 9 && shift == 0 && vgear == 0 {
        gear = 0;
    }
    let step = if gear == 5 && (1..=6).contains(&vgear) {
        i16::from(vgear)
    } else {
        0
    };
    (gear, step)
}

/// Conservative `0x1DB..=0x1DE` `REL_VX_ESTIMATE` veto for `opening` confirmation.
/// Returns `true` if a non-saturated closing velocity (`>= +3.0 m/s`) should block opening.
pub fn ev4_rear_rel_vx_opening_veto(vx_raw: i32) -> bool {
    vx_raw != -1024 && vx_raw != 1023 && vx_raw >= 30
}

/// Conservative `0x1DB..=0x1DE` `REL_VX_ESTIMATE` frame-1 veto for `far_safe`.
/// Returns `true` if a non-saturated closing velocity (`> +1.5 m/s`) violates TTC/headway bounds.
pub fn ev4_rear_rel_vx_far_veto(vx_raw: i32, gap_dm: i32) -> bool {
    if vx_raw == -1024 || vx_raw == 1023 || vx_raw <= 15 {
        return false;
    }
    let rel_vx = f64::from(vx_raw) * 0.1;
    let gap_m = f64::from(gap_dm) * 0.1;
    rel_vx >= 6.0 || gap_m < 6.5 * rel_vx || gap_m - 3.0 * rel_vx < 25.0
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ev4LaneGeometry {
    pub received_mono_time: u64,
    pub left_valid: bool,
    pub left_quality: u8,
    pub left_position_m: f32,
    pub left_shape_valid: bool,
    pub left_heading_rad: f32,
    pub left_curvature_inv_m: f32,
    pub right_valid: bool,
    pub right_quality: u8,
    pub right_position_m: f32,
    pub right_shape_valid: bool,
    pub right_heading_rad: f32,
    pub right_curvature_inv_m: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ev4TelemetrySnapshot {
    pub display_soc_valid: bool,
    pub display_soc_pct: f32,
    pub bms_soc_valid: bool,
    pub bms_soc_pct: f32,
    pub pack_voltage_valid: bool,
    pub pack_voltage_v: f32,
    pub pack_current_valid: bool,
    pub pack_current_a: f32,
    pub pack_power_valid: bool,
    pub pack_power_kw: f32,
    pub battery_temp_valid: bool,
    pub battery_temp_min_c: f32,
    pub battery_temp_max_c: f32,
    pub cell_voltage_valid: bool,
    pub cell_voltage_min_v: f32,
    pub cell_voltage_max_v: f32,
    pub pack_throughput_valid: bool,
    pub pack_throughput_kwh: f32,

    pub dte_range_valid: bool,
    pub dte_range_km: u16,
    pub consumption_valid: bool,
    pub consumption_kwh_per100km: f32,
    pub consumption_clipped: bool,
    pub efficiency_valid: bool,
    pub efficiency_km_per_kwh: f32,
    pub efficiency_clipped: bool,
    pub power_indicator_mode: u8,

    pub cluster_overspeed_active: bool,
    pub illumination_valid: bool,
    pub illumination_level_raw: u16,
    pub outdoor_temp_valid: bool,
    pub outdoor_temp_c: f32,
    pub low_voltage_valid: bool,
    pub low_voltage_v: f32,

    pub charge_phase: u8,
    pub charging_state: u8,
    pub charging_metrics_valid: bool,
    pub charging_voltage_v: f32,
    pub charging_current_a: f32,
    pub charging_power_kw: f32,
    pub charging_current_limit_a: f32,
    pub charge_time_remaining_valid: bool,
    pub charge_time_remaining_min: u16,

    pub virtual_gear: u8,
    pub shift_position_valid: bool,
    pub shift_position: u8,
    pub motor_torque_valid: bool,
    pub motor_front_torque_est_nm: f32,
    pub motor_rear_torque_est_nm: f32,
    pub powertrain_rpm: i16,
    pub imu_aux_valid: bool,
    pub roll_rate_deg_s: f32,
    pub vertical_accel_g: f32,
    pub epb_state_valid: bool,
    pub epb_state: u8,

    pub map_road_valid: bool,
    pub map_functional_road_class: u8,
    pub map_form_of_way: u8,
    pub map_speed_limit_kph: u8,

    pub left_lane_range_valid: bool,
    pub left_lane_start_m: f32,
    pub left_lane_end_m: f32,
    pub right_lane_range_valid: bool,
    pub right_lane_start_m: f32,
    pub right_lane_end_m: f32,
    pub left_boundary_valid: bool,
    pub left_boundary_offset_m: f32,
    pub right_boundary_valid: bool,
    pub right_boundary_offset_m: f32,
    pub left_road_edge_valid: bool,
    pub left_road_edge_offset_m: f32,
    pub left_road_edge_end_m: f32,
    pub right_road_edge_valid: bool,
    pub right_road_edge_offset_m: f32,
    pub right_road_edge_end_m: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ev4DrivingOutput {
    pub fuel_gauge: Option<f32>,
    pub charging: bool,
    pub lane_geometry: Option<Ev4LaneGeometry>,
    pub telemetry: Ev4TelemetrySnapshot,
}

#[derive(Default)]
pub struct Ev4DrivingSignals {
    bus0: BTreeMap<u32, (u64, Vec<u8>)>,
    bus1: BTreeMap<u32, (u64, Vec<u8>)>,
}

impl Ev4DrivingSignals {
    pub fn update(&mut self, packets: &[Packet]) {
        for p in packets {
            let now = p.mono_time;
            if now == 0 {
                continue;
            }
            for f in &p.frames {
                if f.bus == 0 {
                    let Some(expected) = bus0_expected_len(f.address) else {
                        continue;
                    };
                    if f.data.len() != expected {
                        continue;
                    }
                    if hyundai_canfd_checksum(f.address, &f.data) != u16_le(&f.data, 0) {
                        continue;
                    }
                    self.bus0.insert(f.address, (now, f.data.clone()));
                } else if f.bus == 1 {
                    let Some(expected) = bus1_expected_len(f.address) else {
                        continue;
                    };
                    if f.data.len() != expected {
                        continue;
                    }
                    if hyundai_canfd_checksum(f.address, &f.data) != u16_le(&f.data, 0) {
                        continue;
                    }
                    self.bus1.insert(f.address, (now, f.data.clone()));
                }
            }
        }
    }

    fn get0(&self, addr: u32, now: u64, max_age_ns: u64) -> Option<(u64, &[u8])> {
        let (ts, data) = self.bus0.get(&addr)?;
        fresh(*ts, now, max_age_ns).then_some((*ts, data.as_slice()))
    }

    fn get1(&self, addr: u32, now: u64, max_age_ns: u64) -> Option<(u64, &[u8])> {
        let (ts, data) = self.bus1.get(&addr)?;
        fresh(*ts, now, max_age_ns).then_some((*ts, data.as_slice()))
    }

    /// True only when all three `0x060` ESC-off indicators agree (excludes Limited/On).
    pub fn esp_disabled(&self, now: u64) -> bool {
        let Some((_, d)) = self.get0(0x060, now, FAST_MAX_AGE_NS) else {
            return false;
        };
        let tsc = (u16_le(d, 5) >> 2) & 7;
        let off_flag = (d[5] >> 5) & 1;
        let off_status = d[9] & 3;
        tsc == 1 && off_flag == 1 && off_status == 1
    }

    /// Return `(epb_state_raw, epb_applied_bit)` from fresh `0x1F0`, or `None`.
    pub fn epb_state(&self, now: u64) -> Option<(u8, u8)> {
        let (_, d) = self.get0(0x1F0, now, FAST_MAX_AGE_NS)?;
        let state = (d[6] >> 2) & 7;
        (1..=4).contains(&state).then_some((state, d[3] & 1))
    }

    /// Conservative EPB interlock supplement: Applied (with confirm bit) or Applying.
    pub fn epb_engaged(&self, now: u64) -> bool {
        matches!(self.epb_state(now), Some((3, _) | (2, 1)))
    }

    /// Return `(frc, fow, speed_limit_kph)` from active, non-boot `0x363` bus 0.
    pub fn map_road_state(&self, now: u64) -> Option<(u8, u8, u8)> {
        let (_, d) = self.get0(0x363, now, MED_MAX_AGE_NS)?;
        let mut raw = [0u8; 16];
        raw.copy_from_slice(d);
        let u = u128::from_le_bytes(raw);
        let pos_off = ((u >> 64) & 0x1FFF) as u16;
        let pos_path = ((u >> 77) & 0x1F) as u8;
        let pos_avg = ((u >> 85) & 0x1FF) as u16;
        if pos_path != 8 || pos_off >= 8191 || pos_avg == 510 {
            return None;
        }
        let frc = ((u >> 107) & 7) as u8;
        let fow = ((u >> 110) & 0xF) as u8;
        let spc = ((u >> 118) & 0x1F) as u8;
        let speed_kph = if valid_map_speed_code(spc) {
            (spc - 1) * 5
        } else {
            0
        };
        Some((frc, fow, speed_kph))
    }

    pub fn snapshot(&self, now: u64, v_ego_raw: f64) -> Ev4DrivingOutput {
        let mut out = Ev4DrivingOutput::default();
        let t = &mut out.telemetry;

        // --- 0x235: BMS SoC, Pack Voltage, Charge Phase ---
        let mut pack_v: Option<f64> = None;
        let mut pack_v_ts = 0u64;
        if let Some((ts_235, d)) = self.get0(0x235, now, MED_MAX_AGE_NS) {
            let bms_soc_raw = d[10];
            if bms_soc_raw > 0 && bms_soc_raw <= 200 {
                t.bms_soc_valid = true;
                t.bms_soc_pct = f32::from(bms_soc_raw) * 0.5;
            }
            let phase = (d[12] >> 2) & 3;
            t.charge_phase = phase;
            if matches!(phase, 1 | 2) && v_ego_raw.abs() < 0.5 {
                out.charging = true;
            }
            let pv_raw = u16_le(d, 13);
            if pv_raw > 500 && pv_raw < 0xFFFF {
                let pv = f64::from(pv_raw) * 0.1;
                t.pack_voltage_valid = true;
                t.pack_voltage_v = pv as f32;
                pack_v = Some(pv);
                pack_v_ts = ts_235;
            }
        }

        // --- 0x2FA: Display SoC, Pack Current, Coarse Cell V, Temp, LV ---
        let mut lv_fallback: Option<f32> = None;
        let mut temp_fallback: Option<(f32, f32)> = None;
        if let Some((ts_2fa, d)) = self.get0(0x2FA, now, MED_MAX_AGE_NS) {
            let soc_raw = d[15];
            if soc_raw > 0 && soc_raw <= 200 {
                let soc_pct = f32::from(soc_raw) * 0.5;
                t.display_soc_valid = true;
                t.display_soc_pct = soc_pct;
                out.fuel_gauge = Some(soc_pct / 100.0);
            }
            let cur_raw = i16_le(d, 8);
            if cur_raw != i16::MIN && cur_raw != i16::MAX {
                let cur = f64::from(cur_raw) * 0.1;
                t.pack_current_valid = true;
                t.pack_current_a = cur as f32;
                if let Some(pv) = pack_v {
                    if ts_2fa.abs_diff(pack_v_ts) <= PACK_POWER_SKEW_NS {
                        t.pack_power_valid = true;
                        t.pack_power_kw = (pv * cur / 1000.0) as f32;
                    }
                }
            }
            let (cmin_raw, cmax_raw) = (d[6], d[7]);
            if cmin_raw > 0 && cmin_raw <= cmax_raw && cmax_raw < 255 {
                t.cell_voltage_valid = true;
                t.cell_voltage_min_v = f32::from(cmin_raw) * 0.02;
                t.cell_voltage_max_v = f32::from(cmax_raw) * 0.02;
            }
            let (tmin_c, tmax_c) = (d[10] as i8, d[11] as i8);
            if (-50..=100).contains(&tmin_c) && tmin_c <= tmax_c && tmax_c <= 100 {
                temp_fallback = Some((f32::from(tmin_c), f32::from(tmax_c)));
            }
            let lv_2fa = f64::from(d[14]) * 0.1;
            if (6.0..=18.0).contains(&lv_2fa) {
                lv_fallback = Some(lv_2fa as f32);
            }
        }

        // --- 0x360 bus 0: Fine Battery Temp (0.1 degC), fallback 0x2FA ---
        if let Some((_, d)) = self.get0(0x360, now, MED_MAX_AGE_NS) {
            let tmin = f64::from(i16_le(d, 6)) * 0.1;
            let tmax = f64::from(i16_le(d, 8)) * 0.1;
            if (-50.0..=100.0).contains(&tmin) && tmin <= tmax && tmax <= 100.0 {
                t.battery_temp_valid = true;
                t.battery_temp_min_c = tmin as f32;
                t.battery_temp_max_c = tmax as f32;
            }
        }
        if !t.battery_temp_valid {
            if let Some((tmin, tmax)) = temp_fallback {
                t.battery_temp_valid = true;
                t.battery_temp_min_c = tmin;
                t.battery_temp_max_c = tmax;
            }
        }

        // --- 0x4FA: Cumulative Pack Throughput (10 kWh steps) ---
        if let Some((_, d)) = self.get0(0x4FA, now, SLOW_MAX_AGE_NS) {
            let raw_tp = u16_le(d, 3);
            if raw_tp > 0 && raw_tp < 0xFFFF {
                t.pack_throughput_valid = true;
                t.pack_throughput_kwh = f32::from(raw_tp) * 10.0;
            }
        }

        // --- 0x2B5: DTE, Consumption, Efficiency, Power Indicator Mode ---
        if let Some((_, d)) = self.get0(0x2B5, now, MED_MAX_AGE_NS) {
            let dte = u16_le(d, 8) & 0x3FF;
            if (1..=1022).contains(&dte) {
                t.dte_range_valid = true;
                t.dte_range_km = dte;
            }
            t.power_indicator_mode = ((u16_le(d, 13) >> 2) & 0xF) as u8;
            let cons = d[27];
            if cons <= 124 {
                t.consumption_valid = true;
                t.consumption_kwh_per100km = f32::from(cons) * 0.5;
                t.consumption_clipped = cons == 124;
            }
            let eff = d[28];
            if eff <= 124 {
                t.efficiency_valid = true;
                t.efficiency_km_per_kwh = f32::from(eff) * 0.1;
                t.efficiency_clipped = eff == 124;
            }
        }

        // --- 0x1FA: Cluster Overspeed Flag ---
        if let Some((_, d)) = self.get0(0x1FA, now, MED_MAX_AGE_NS) {
            t.cluster_overspeed_active = ((d[15] >> 4) & 1) != 0;
        }

        // --- 0x41C: Illumination Level (50..=1000) ---
        if let Some((_, d)) = self.get0(0x41C, now, MED_MAX_AGE_NS) {
            let illum = (u16_le(d, 14) >> 6) & 0x3FF;
            if (50..=1000).contains(&illum) {
                t.illumination_valid = true;
                t.illumination_level_raw = illum;
            }
        }

        // --- 0x2B0: Outdoor Temperature (0.5 degC - 40) ---
        if let Some((_, d)) = self.get0(0x2B0, now, MED_MAX_AGE_NS) {
            let oat_raw = d[10];
            if (1..=254).contains(&oat_raw) {
                t.outdoor_temp_valid = true;
                t.outdoor_temp_c = f32::from(oat_raw) * 0.5 - 40.0;
            }
        }

        // --- 0x357: Fine 12V Supply Voltage (fallback 0x2FA) ---
        if let Some((_, d)) = self.get0(0x357, now, MED_MAX_AGE_NS) {
            let lv = f64::from(u16_le(d, 16)) * 0.001;
            if (6.0..=18.0).contains(&lv) {
                t.low_voltage_valid = true;
                t.low_voltage_v = lv as f32;
            }
        }
        if !t.low_voltage_valid {
            if let Some(lv) = lv_fallback {
                t.low_voltage_valid = true;
                t.low_voltage_v = lv;
            }
        }

        // --- 0x33A: Charging Voltage, Current, Power, Current Limit ---
        if let Some((_, d)) = self.get0(0x33A, now, MED_MAX_AGE_NS) {
            let state = d[21] & 7;
            t.charging_state = state;
            let v_word = u16_le(d, 8);
            let i_word = u16_le(d, 10);
            let p_word = u32::from_le_bytes([d[21], d[22], d[23], 0]);
            let p_raw = ((p_word >> 7) & 0x1FF) as u16;
            let lim_raw = u16_le(d, 5) & 0xFFF;
            let v_ok = (v_word & 0xF000) == 0;
            let i_ok = (i_word & 0xF800) == 0;
            if state == 1 && v_ok && i_ok && (i_word & 0x7FF) > 0 && p_raw < 511 {
                t.charging_metrics_valid = true;
                t.charging_voltage_v = (f64::from(v_word & 0xFFF) * 0.1) as f32;
                t.charging_current_a = (f64::from(i_word & 0x7FF) * 0.1) as f32;
                t.charging_power_kw = f32::from(p_raw);
                if lim_raw != 3500 {
                    t.charging_current_limit_a = (f64::from(lim_raw) * 0.1) as f32;
                }
            }
        }

        // --- 0x1F5: Charge Time Remaining (min) ---
        if let Some((_, d)) = self.get0(0x1F5, now, MED_MAX_AGE_NS) {
            let mins = u16_le(d, 21);
            if mins > 0 && mins < 0xFFFF {
                t.charge_time_remaining_valid = true;
                t.charge_time_remaining_min = mins;
            }
        }

        // --- 0x035: Shift Position, Virtual Gear, Motor Torque Estimates, RPM ---
        if let Some((_, d)) = self.get0(0x035, now, FAST_MAX_AGE_NS) {
            let shift = d[4] & 7;
            if valid_shift_position(shift) {
                t.shift_position_valid = true;
                t.shift_position = shift;
            }
            let vgear = d[31] & 7;
            if vgear <= 6 {
                t.virtual_gear = vgear;
            }
            let front_raw = signed(u32::from(u16_le(d, 12) & 0x3FFF), 14);
            let rear_raw = signed(u32::from(u16_le(d, 14) & 0x3FFF), 14);
            let rpm = i16_le(d, 28);
            if !matches!(front_raw, -8192 | 8191)
                && !matches!(rear_raw, -8192 | 8191)
                && !matches!(rpm, i16::MIN | i16::MAX)
            {
                t.motor_torque_valid = true;
                t.motor_front_torque_est_nm = (f64::from(front_raw) * 0.1) as f32;
                t.motor_rear_torque_est_nm = (f64::from(rear_raw) * 0.1) as f32;
                t.powertrain_rpm = rpm;
            }
        }

        // --- 0x04A: IMU Roll Rate & Vertical Acceleration ---
        if let Some((_, d)) = self.get0(0x04A, now, FAST_MAX_AGE_NS) {
            let roll_raw = u16_le(d, 24);
            let vert_raw = u16_le(d, 26);
            if roll_raw > 0 && roll_raw < 0xFFFF && vert_raw > 0 && vert_raw < 0xFFFF {
                t.imu_aux_valid = true;
                t.roll_rate_deg_s = (f64::from(roll_raw) * 0.005 - 163.84) as f32;
                t.vertical_accel_g = (f64::from(vert_raw) * 0.000127465 - 4.17677312) as f32;
            }
        }

        // --- 0x1F0: EPB State ---
        if let Some((state, _)) = self.epb_state(now) {
            t.epb_state_valid = true;
            t.epb_state = state;
        }

        // --- 0x363 bus 0: Current Map Road Attributes ---
        if let Some((frc, fow, speed_kph)) = self.map_road_state(now) {
            t.map_road_valid = true;
            t.map_functional_road_class = frc;
            t.map_form_of_way = fow;
            t.map_speed_limit_kph = speed_kph;
        }

        // --- Bus 1 0x360: Ego Lane Geometry -> StockLaneGeometry ---
        if let Some((ts_360, d)) = self.get1(0x360, now, FAST_MAX_AGE_NS) {
            let left_off = u16_le(d, 3) & 0x1FFF;
            let right_off = u16_le(d, 5) & 0x1FFF;
            let left_hdg = u16_le(d, 8) & 0xFFF;
            let right_hdg = u16_le(d, 12) & 0xFFF;
            let left_curv = u32_le(d, 16) & 0x3FFFF;
            let right_curv = u32_le(d, 20) & 0x3FFFF;
            let left_ok = left_hdg != LANE_HEADING_UNAVAILABLE;
            let right_ok = right_hdg != LANE_HEADING_UNAVAILABLE;
            if left_ok || right_ok {
                let mut g = Ev4LaneGeometry {
                    received_mono_time: ts_360,
                    ..Ev4LaneGeometry::default()
                };
                if left_ok {
                    g.left_valid = true;
                    g.left_quality = 3;
                    g.left_position_m = (f64::from(left_off) * 0.01 - 30.0) as f32;
                    g.left_shape_valid = true;
                    g.left_heading_rad = (f64::from(left_hdg) * 0.000977 - 2.0) as f32;
                    g.left_curvature_inv_m = (f64::from(left_curv) * 0.000000977 - 0.125) as f32;
                }
                if right_ok {
                    g.right_valid = true;
                    g.right_quality = 3;
                    g.right_position_m = (f64::from(right_off) * 0.01 - 30.0) as f32;
                    g.right_shape_valid = true;
                    g.right_heading_rad = (f64::from(right_hdg) * 0.000977 - 2.0) as f32;
                    g.right_curvature_inv_m = (f64::from(right_curv) * 0.000000977 - 0.125) as f32;
                }
                out.lane_geometry = Some(g);
            }
        }

        // --- Bus 1 0x361: Outer Boundaries ---
        if let Some((_, d)) = self.get1(0x361, now, FAST_MAX_AGE_NS) {
            let l_hdg = u16_le(d, 8) & 0xFFF;
            let r_hdg = u16_le(d, 12) & 0xFFF;
            if l_hdg != LANE_HEADING_UNAVAILABLE {
                t.left_boundary_valid = true;
                t.left_boundary_offset_m = (f64::from(u16_le(d, 3) & 0x1FFF) * 0.01 - 30.0) as f32;
            }
            if r_hdg != LANE_HEADING_UNAVAILABLE {
                t.right_boundary_valid = true;
                t.right_boundary_offset_m =
                    (f64::from(u16_le(d, 5) & 0x1FFF) * 0.01 - 30.0) as f32;
            }
        }

        // --- Bus 1 0x362: Lane Start/End Ranges ---
        if let Some((_, d)) = self.get1(0x362, now, FAST_MAX_AGE_NS) {
            let l_end = f64::from(u16_le(d, 10) & 0x7FF) * 0.1;
            let r_end = f64::from(u16_le(d, 12) & 0x7FF) * 0.1;
            let l_start = f64::from(u16_le(d, 14) & 0x7FF) * 0.1;
            let r_start = f64::from(u16_le(d, 16) & 0x7FF) * 0.1;
            if l_end > l_start {
                t.left_lane_range_valid = true;
                t.left_lane_start_m = l_start as f32;
                t.left_lane_end_m = l_end as f32;
            }
            if r_end > r_start {
                t.right_lane_range_valid = true;
                t.right_lane_start_m = r_start as f32;
                t.right_lane_end_m = r_end as f32;
            }
        }

        // --- Bus 1 0x363 & 0x364: Road Edges ---
        for addr in [0x363, 0x364] {
            let Some((_, d)) = self.get1(addr, now, FAST_MAX_AGE_NS) else {
                continue;
            };
            let side = d[7] & 0xF;
            let hdg = u16_le(d, 24) & 0xFFF;
            let start_m = f64::from(u16_le(d, 10)) * 0.005;
            let end_m = f64::from(u16_le(d, 12)) * 0.005;
            if hdg == LANE_HEADING_UNAVAILABLE || end_m <= start_m {
                continue;
            }
            let off_m = (f64::from(u16_le(d, 28) & 0x1FFF) * 0.01 - 30.0) as f32;
            if side == 1 {
                t.left_road_edge_valid = true;
                t.left_road_edge_offset_m = off_m;
                t.left_road_edge_end_m = end_m as f32;
            } else if side == 2 {
                t.right_road_edge_valid = true;
                t.right_road_edge_offset_m = off_m;
                t.right_road_edge_end_m = end_m as f32;
            }
        }

        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Frame;

    fn signed(address: u32, mut data: Vec<u8>, bus: u8) -> Frame {
        let crc = hyundai_canfd_checksum(address, &data);
        data[0..2].copy_from_slice(&crc.to_le_bytes());
        Frame { address, data, bus }
    }

    #[test]
    fn corner_track_id_ignores_motion_state_and_zero() {
        assert_eq!(ev4_corner_track_id(&[]), None);
        assert_eq!(ev4_corner_track_id(&[0; 24]), None);
        assert_eq!(ev4_corner_track_id(&[0; 32]), None);
        for tid in [1u8, 0x91, 0x9E, 255] {
            let mut buf = [0u8; 32];
            buf[5] = tid;
            buf[6] = 0x0F;
            assert_eq!(ev4_corner_track_id(&buf), Some(tid));
        }
    }

    #[test]
    fn virtual_gear_override_vgs_park_and_rejections() {
        let mut normal = [0u8; 32];
        normal[4] = 5;
        normal[24] = 5;
        assert_eq!(ev4_virtual_gear_override(&normal, 5), (5, 0));

        for step in 1..=6u8 {
            let mut vgs = [0u8; 32];
            vgs[4] = 5;
            vgs[24] = 12;
            vgs[31] = step;
            assert_eq!(ev4_virtual_gear_override(&vgs, 4), (5, i16::from(step)));
        }

        // Malformed VGS must not force Drive
        for (shift, b24, vg) in [(7, 12, 3), (5, 12, 0), (5, 12, 7), (5, 4, 3)] {
            let mut bad = [0u8; 32];
            bad[4] = shift;
            bad[24] = b24;
            bad[31] = vg;
            assert_eq!(ev4_virtual_gear_override(&bad, 4), (4, 0));
        }

        let mut pinit = [0u8; 32];
        pinit[24] = 9;
        assert_eq!(ev4_virtual_gear_override(&pinit, 1), (0, 0));
        assert_eq!(ev4_virtual_gear_override(&[0u8; 16], 4), (4, 0));
    }

    #[test]
    fn rear_rel_vx_conservative_vetoes() {
        assert!(!ev4_rear_rel_vx_opening_veto(-1024));
        assert!(!ev4_rear_rel_vx_opening_veto(1023));
        assert!(!ev4_rear_rel_vx_opening_veto(29));
        assert!(ev4_rear_rel_vx_opening_veto(30));

        assert!(!ev4_rear_rel_vx_far_veto(-1024, 300));
        assert!(!ev4_rear_rel_vx_far_veto(1023, 300));
        assert!(!ev4_rear_rel_vx_far_veto(15, 300));
        assert!(ev4_rear_rel_vx_far_veto(80, 450)); // +8 m/s at 45 m
        assert!(!ev4_rear_rel_vx_far_veto(30, 570)); // +3 m/s at 57 m -> safe
    }

    #[test]
    fn esc_epb_map_and_full_telemetry_parity() {
        let mut rx = Ev4DrivingSignals::default();
        let t0 = 20_000_000_000u64;

        let mut d060 = vec![0u8; 32];
        d060[5] = (1 << 2) | (1 << 5);
        d060[9] = 1;

        let mut d1f0 = vec![0u8; 16];
        d1f0[6] = 3 << 2;

        let mut d235 = vec![0u8; 32];
        d235[10] = 145;
        d235[12] = 2 << 2;
        d235[13..15].copy_from_slice(&3500u16.to_le_bytes());

        let mut d2fa = vec![0u8; 32];
        d2fa[6] = 180;
        d2fa[7] = 182;
        d2fa[8..10].copy_from_slice(&(-1000i16).to_le_bytes());
        d2fa[10] = 18;
        d2fa[11] = 20;
        d2fa[14] = 138;
        d2fa[15] = 150;

        let mut d360 = vec![0u8; 32];
        d360[6..8].copy_from_slice(&185i16.to_le_bytes());
        d360[8..10].copy_from_slice(&202i16.to_le_bytes());

        let mut d4fa = vec![0u8; 32];
        d4fa[3..5].copy_from_slice(&42u16.to_le_bytes());

        let mut d2b5 = vec![0u8; 32];
        d2b5[8..10].copy_from_slice(&320u16.to_le_bytes());
        d2b5[13..15].copy_from_slice(&(3u16 << 2).to_le_bytes());
        d2b5[27] = 33;
        d2b5[28] = 124;

        let mut d1fa = vec![0u8; 32];
        d1fa[15] = 1 << 4;

        let mut d41c = vec![0u8; 16];
        d41c[14..16].copy_from_slice(&(420u16 << 6).to_le_bytes());

        let mut d2b0 = vec![0u8; 32];
        d2b0[10] = 105;

        let mut d357 = vec![0u8; 32];
        d357[16..18].copy_from_slice(&14321u16.to_le_bytes());

        let mut d33a = vec![0u8; 32];
        d33a[5..7].copy_from_slice(&1500u16.to_le_bytes());
        d33a[8..10].copy_from_slice(&3500u16.to_le_bytes());
        d33a[10..12].copy_from_slice(&1000u16.to_le_bytes());
        let p33a = 1u32 | (35u32 << 7);
        d33a[21..24].copy_from_slice(&p33a.to_le_bytes()[..3]);

        let mut d1f5 = vec![0u8; 32];
        d1f5[21..23].copy_from_slice(&45u16.to_le_bytes());

        let mut d035 = vec![0u8; 32];
        d035[4] = 5;
        d035[12..14].copy_from_slice(&((-125i32 & 0x3FFF) as u16).to_le_bytes());
        d035[14..16].copy_from_slice(&(450u16).to_le_bytes());
        d035[28..30].copy_from_slice(&2400i16.to_le_bytes());
        d035[31] = 3;

        let mut d04a = vec![0u8; 32];
        d04a[24..26].copy_from_slice(&32768u16.to_le_bytes());
        d04a[26..28].copy_from_slice(&40613u16.to_le_bytes());

        let u363: u128 = (500u128 << 64)
            | (8u128 << 77)
            | (1u128 << 107)
            | (2u128 << 110)
            | (21u128 << 118);
        let d363 = u363.to_le_bytes().to_vec();

        let mut b1_360 = vec![0u8; 32];
        b1_360[3..5].copy_from_slice(&2825u16.to_le_bytes());
        b1_360[5..7].copy_from_slice(&3175u16.to_le_bytes());
        b1_360[8..10].copy_from_slice(&2047u16.to_le_bytes());
        b1_360[12..14].copy_from_slice(&2047u16.to_le_bytes());
        b1_360[16..20].copy_from_slice(&127943u32.to_le_bytes());
        b1_360[20..24].copy_from_slice(&127943u32.to_le_bytes());

        let mut b1_361 = vec![0u8; 32];
        b1_361[3..5].copy_from_slice(&2480u16.to_le_bytes());
        b1_361[8..10].copy_from_slice(&2047u16.to_le_bytes());
        b1_361[12..14].copy_from_slice(&LANE_HEADING_UNAVAILABLE.to_le_bytes());

        let mut b1_362 = vec![0u8; 32];
        b1_362[10..12].copy_from_slice(&650u16.to_le_bytes());
        b1_362[14..16].copy_from_slice(&200u16.to_le_bytes());
        b1_362[12..14].copy_from_slice(&100u16.to_le_bytes());
        b1_362[16..18].copy_from_slice(&200u16.to_le_bytes());

        let mut b1_363 = vec![0u8; 32];
        b1_363[7] = 1;
        b1_363[12..14].copy_from_slice(&9000u16.to_le_bytes());
        b1_363[24..26].copy_from_slice(&2047u16.to_le_bytes());
        b1_363[28..30].copy_from_slice(&2650u16.to_le_bytes());

        let mut b1_364 = vec![0u8; 32];
        b1_364[7] = 2;
        b1_364[12..14].copy_from_slice(&10000u16.to_le_bytes());
        b1_364[24..26].copy_from_slice(&2047u16.to_le_bytes());
        b1_364[28..30].copy_from_slice(&3400u16.to_le_bytes());

        rx.update(&[Packet {
            mono_time: t0,
            frames: vec![
                signed(0x060, d060, 0),
                signed(0x1F0, d1f0, 0),
                signed(0x235, d235, 0),
                signed(0x2FA, d2fa, 0),
                signed(0x360, d360, 0),
                signed(0x4FA, d4fa, 0),
                signed(0x2B5, d2b5, 0),
                signed(0x1FA, d1fa, 0),
                signed(0x41C, d41c, 0),
                signed(0x2B0, d2b0, 0),
                signed(0x357, d357, 0),
                signed(0x33A, d33a, 0),
                signed(0x1F5, d1f5, 0),
                signed(0x035, d035, 0),
                signed(0x04A, d04a, 0),
                signed(0x363, d363, 0),
                signed(0x360, b1_360, 1),
                signed(0x361, b1_361, 1),
                signed(0x362, b1_362, 1),
                signed(0x363, b1_363, 1),
                signed(0x364, b1_364, 1),
            ],
        }]);

        assert!(rx.esp_disabled(t0));
        assert!(!rx.esp_disabled(t0 + FAST_MAX_AGE_NS + 1));
        assert!(rx.epb_engaged(t0));
        assert_eq!(rx.map_road_state(t0), Some((1, 2, 100)));

        let out = rx.snapshot(t0, 0.0);
        assert_eq!(out.fuel_gauge, Some(0.75));
        assert!(out.charging);
        let g = out.lane_geometry.unwrap();
        assert!(g.left_valid && g.right_valid);
        assert!((g.left_position_m - (-1.75)).abs() < 1e-3);
        assert!((g.right_position_m - 1.75).abs() < 1e-3);

        let t = out.telemetry;
        assert!(t.display_soc_valid && (t.display_soc_pct - 75.0).abs() < 1e-3);
        assert!(t.bms_soc_valid && (t.bms_soc_pct - 72.5).abs() < 1e-3);
        assert!(t.pack_power_valid && (t.pack_power_kw - (-35.0)).abs() < 1e-3);
        assert!(t.battery_temp_valid && (t.battery_temp_min_c - 18.5).abs() < 1e-3);
        assert!(t.pack_throughput_valid && (t.pack_throughput_kwh - 420.0).abs() < 1e-3);
        assert!(t.dte_range_valid && t.dte_range_km == 320);
        assert!(t.consumption_valid && (t.consumption_kwh_per100km - 16.5).abs() < 1e-3 && !t.consumption_clipped);
        assert!(t.efficiency_valid && (t.efficiency_km_per_kwh - 12.4).abs() < 1e-3 && t.efficiency_clipped);
        assert_eq!(t.power_indicator_mode, 3);
        assert!(t.cluster_overspeed_active);
        assert!(t.illumination_valid && t.illumination_level_raw == 420);
        assert!(t.outdoor_temp_valid && (t.outdoor_temp_c - 12.5).abs() < 1e-3);
        assert!(t.low_voltage_valid && (t.low_voltage_v - 14.321).abs() < 1e-3);
        assert!(t.charging_metrics_valid && (t.charging_power_kw - 35.0).abs() < 1e-3);
        assert!(t.charge_time_remaining_valid && t.charge_time_remaining_min == 45);
        assert!(t.shift_position_valid && t.shift_position == 5 && t.virtual_gear == 3);
        assert!(t.motor_torque_valid && (t.motor_front_torque_est_nm - (-12.5)).abs() < 1e-3);
        assert_eq!(t.powertrain_rpm, 2400);
        assert!(t.imu_aux_valid && t.roll_rate_deg_s.abs() < 1e-3 && (t.vertical_accel_g - 1.0).abs() < 1e-3);
        assert!(t.left_boundary_valid && !t.right_boundary_valid);
        assert!(t.left_lane_range_valid && !t.right_lane_range_valid);
        assert!(t.left_road_edge_valid && t.right_road_edge_valid);

        assert!(!rx.snapshot(t0, 2.0).charging);
        assert!(rx.snapshot(t0 + SLOW_MAX_AGE_NS, 0.0).telemetry.pack_throughput_valid);
        assert!(!rx.snapshot(t0 + SLOW_MAX_AGE_NS, 0.0).telemetry.display_soc_valid);
    }

    #[test]
    fn bad_crc_bus_dlc_and_boot_map_rejected() {
        let mut rx = Ev4DrivingSignals::default();
        let t0 = 10_000_000_000u64;
        let mut bad_crc = vec![0u8; 32];
        bad_crc[10] = 160;
        let mut wrong_bus = vec![0u8; 32];
        wrong_bus[10] = 160;
        let u363_boot: u128 = (100u128 << 64) | (1u128 << 107) | (2u128 << 110) | (21u128 << 118);
        rx.update(&[Packet {
            mono_time: t0,
            frames: vec![
                Frame { address: 0x235, data: bad_crc, bus: 0 },
                signed(0x235, wrong_bus, 2),
                signed(0x363, u363_boot.to_le_bytes().to_vec(), 0),
            ],
        }]);
        assert!(!rx.snapshot(t0, 0.0).telemetry.bms_soc_valid);
        assert_eq!(rx.map_road_state(t0), None);
    }
}
