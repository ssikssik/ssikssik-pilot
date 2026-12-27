use super::{
    bus::CanBus,
    camera_sync::{CameraSync, SyncInput},
    cluster_fields,
    cluster_hud::{self, HudInput},
    flags as f,
    lead::Lead,
    wire::{get, remove_counter, set, CanWriter, Values},
    Error,
};
use openpilot_can::Frame;

#[derive(Default)]
pub struct ClusterMessages<'a> {
    pub lfahda: Option<&'a Values>,
    pub adrv161: Option<&'a Values>,
    pub adrv200: Option<&'a Values>,
    pub adrv1ea: Option<&'a Values>,
    pub ccnc162: Option<&'a Values>,
    pub buttons: Option<&'a Values>,
    pub buttons_alt2: Option<&'a Values>,
    pub scc: Option<&'a Values>,
}

pub const HAZARD_REQUEST_BIT: usize = 104;
const HAZARD_FAST_PERIOD: u32 = 30;
const HAZARD_FAST_ON: u32 = 20;

/// `CanfdHazardTest` 1: held on; 2: fast flash (20 frames on / 10 off at 100 Hz).
pub fn hazard_request(mode: i32, frame: u32) -> bool {
    mode == 1 || (mode == 2 && frame % HAZARD_FAST_PERIOD < HAZARD_FAST_ON)
}

/// Cluster state carrot keeps on `create_ccnc_messages`.
#[derive(Default)]
pub struct ClusterState {
    pub sync: CameraSync,
    pub alt2_hud_recovery: super::cluster_buttons::Alt2HudRecovery,
    pub display: super::ccnc_display::CcncDisplay,
    pub tunnel_refusal: cluster_hud::TunnelRefusal,
    pub side_radar: super::side_radar::SideRadar,
    pub extras: super::cluster_extras::Extras,
}

pub struct ClusterInput<'a> {
    pub bus: CanBus,
    pub flags: u32,
    pub hud: HudInput,
    pub main_mode: bool,
    pub acc_mode: f64,
    pub speed: f64,
    pub stopping: bool,
    pub interlock: bool,
    pub button_name: &'a str,
    pub lane_changing: u8,
    pub corner_radar: i32,
    pub debug: i32,
    pub leads: &'a [Lead],
    pub path: (&'a [f64], &'a [f64]),
    pub hud_lateral: Option<f64>,
    pub lane_warnings: [bool; 2],
    pub scc_main_ready: bool,
    pub can_timeout: bool,
    pub motorway: bool,
    pub gas_pressed: bool,
    pub regen_braking: bool,
    pub paddle_hold: bool,
    pub model_present: bool,
    pub hud_1ea_fresh: bool,
    pub camera_hud_fresh: bool,
    pub now_ns: Option<u64>,
    pub can_now_ns: Option<u64>,
    /// For the camera set-speed/gap sync (carrot PR580).
    pub set_kph: f64,
    pub v_ego_cluster: f64,
    pub metric: bool,
    /// CcncFrontRadarSide and the radar side leads it draws.
    pub front_radar_side: super::side_radar::Mode,
    pub side_leads: [Option<super::side_radar::SideLead>; 2],
    /// CcncClusterDisplay extras and the CanfdDebug probe.
    pub extras: &'a super::cluster_extras::ExtrasInput,
    /// `carState.naviTunnel`: show `TUNNEL_REFUSAL_TEXT` on 0x161 when blinker is active.
    pub tunnel: bool,
    /// `modelV2.meta.laneChangeDouble`: queued second lane change -> 0x1ea `AUTOLANECHANGE_MSG = 3`.
    pub lane_change_double: bool,
    /// `CanfdHazardTest`: 1 held / 2 fast flash -> 0x1ea bit 104.
    pub hazard_mode: i32,
    /// EV4 display-only fallback: fill empty `ADRV_0x1ea` LF/RF/LR/RR slots when stock HDA is off.
    pub ev4_side_display: bool,
    pub(super) ev4_rear_display: [Option<super::ev4_rear_objects::RearDisplay>; 2],
}

/// The camera's SCC output is replaced only with openpilot longitudinal control.
/// Keep its MAIN available for OEM display objects independently of engagement.
pub(super) fn keep_stock_scc_main(i: &ClusterInput<'_>, source: &ClusterMessages<'_>) -> bool {
    i.corner_radar > 0
        && source.scc.is_some()
        && source.lfahda.is_some()
        && i.scc_main_ready
        && i.speed.is_finite()
        && i.speed > 3.
        && !i.interlock
}

/// The EV4 HDA icon (0x161/0x1e0) follows openpilot engagement, but the
/// camera can leave 0x1ea in OFF while the display-only side slots are filled.
/// Use only the gray/standby display state; never manufacture OEM green,
/// blinking, lane-change or fault states. Read fault bits before HUD filtering.
fn ev4_side_view_ready(i: &ClusterInput<'_>, source: &ClusterMessages<'_>) -> bool {
    i.ev4_side_display
        && i.hud.ev4
        && i.hud.enabled
        && i.hud.main_enabled
        && i.scc_main_ready
        && !i.interlock
        && source
            .adrv1ea
            .is_some_and(|data| data.get("HDA_MODE2") == Some(&0.))
        && source.ccnc162.is_some_and(|data| {
            ["FAULT_HDA", "FAULT_LCA", "FAULT_SCC", "FAULT_DAS"]
                .iter()
                .all(|name| data.get(*name) == Some(&0.))
        })
}

pub use super::cluster_buttons::alt2_request;

pub fn messages(
    writer: &mut CanWriter,
    state: &mut ClusterState,
    i: &ClusterInput<'_>,
    source: &ClusterMessages<'_>,
) -> Result<Vec<Frame>, Error> {
    if i.flags & f::CAMERA_SCC == 0 {
        return Ok(Vec::new());
    }
    let frame = i.hud.frame;
    let side_view_ready = ev4_side_view_ready(i, source);
    let hda = match source.lfahda {
        Some(data) => get(data, "HDA_CntrlModSta")?,
        None => 0.,
    };
    let lfa = match source.lfahda {
        Some(data) => get(data, "HDA_LFA_SymSta")?,
        None => 0.,
    };
    let mut result = Vec::with_capacity(6);
    if frame.is_multiple_of(2) {
        if source.buttons_alt2.is_some() {
            result.push(alt2_request(writer, &mut state.alt2_hud_recovery, i, source)?);
        } else if let Some(original) = source.buttons {
            let mut data = original.clone();
            let driver_pressed = get(original, "LFA_BTN")? != 0.
                || get(original, "CRUISE_BUTTONS")? != 0.
                || original
                    .get("ADAPTIVE_CRUISE_MAIN_BTN")
                    .copied()
                    .unwrap_or(0.)
                    != 0.
                || original
                    .get("NORMAL_CRUISE_MAIN_BTN")
                    .copied()
                    .unwrap_or(0.)
                    != 0.;
            data.insert("NORMAL_CRUISE_MAIN_BTN".into(), 0.);
            state.sync.note_driver(frame, driver_pressed);
            if keep_stock_scc_main(i, source)
                && !i.hud.enabled
                && !i.main_mode
                && !driver_pressed
                && frame % 200 > 10
                && frame % 200 <= 16
            {
                data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
            }
            if lfa == 0. && !frame.is_multiple_of(200) && frame % 200 < 12 {
                data.insert("LFA_BTN".into(), 1.);
            }
            if i.hud.enabled && !i.interlock {
                if !i.main_mode {
                    if frame % 200 > 10 && frame % 200 <= 16 && i.speed > 3. {
                        data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
                    }
                } else if [0., 4.].contains(&i.acc_mode) {
                    if frame % 200 > 10 && frame % 200 <= 16 && i.speed > 3. {
                        data.insert("CRUISE_BUTTONS".into(), 2.);
                    }
                } else if source
                    .scc
                    .is_some_and(|data| data.get("InfoDisplay") == Some(&4.))
                {
                    if frame % 30 > 10 && frame % 30 <= 16 && !i.stopping {
                        data.insert("CRUISE_BUTTONS".into(), 2.);
                    }
                } else if let Some(button) = source
                    .scc
                    .map(|scc| {
                        Ok::<_, Error>(state.sync.button(
                            &SyncInput {
                                camera_set: get(scc, "VSetDis")?,
                                camera_gap: get(scc, "DISTANCE_SETTING")?,
                                acc_mode: i.acc_mode,
                                set_kph: i.set_kph,
                                v_ego: i.speed,
                                v_ego_cluster: i.v_ego_cluster,
                                metric: i.metric,
                                bars: i.hud.gap,
                            },
                            frame,
                        ))
                    })
                    .transpose()?
                    .filter(|button| *button != 0)
                {
                    // carrot PR580: keep the camera's stock SCC set speed and
                    // gap in step for a drop-out hand-over.
                    data.insert("CRUISE_BUTTONS".into(), f64::from(button));
                } else if source
                    .adrv1ea
                    .is_some_and(|data| data.get("HDA_MODE2") == Some(&0.))
                    && frame % 1000 > 10
                    && frame % 1000 <= 16
                    && i.speed > 3.
                {
                    data.insert("ADAPTIVE_CRUISE_MAIN_BTN".into(), 1.);
                }
            }
            result.push(writer.frame(i.button_name, i.bus.cam, &data, None)?);
        }
    }
    if frame.is_multiple_of(5) {
        if let Some(original) = source.adrv161 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            cluster_hud::hud(&mut data, &i.hud, &mut state.display)?;
            if side_view_ready {
                data.insert("CENTERLINE".into(), 1.);
            }
            state.tunnel_refusal.apply(&mut data, &i.hud, i.tunnel)?;
            super::cluster_extras::adrv161(&mut data, i.extras)?;
            result.push(writer.frame("ADRV_0x161", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = source.adrv200 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            data.insert("TauGapSet".into(), i.hud.gap);
            result.push(writer.frame("ADRV_0x200", i.bus.ecan, &data, counter)?);
        }
        if let Some(original) = source.adrv1ea {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            set(
                &mut data,
                &[
                    (
                        "LEFT_BLINK_HOLD",
                        if i.lane_changing == 3 { 1. } else { 0. },
                    ),
                    (
                        "RIGHT_BLINK_HOLD",
                        if i.lane_changing == 4 { 1. } else { 0. },
                    ),
                ],
            );
            cluster_fields::lane_lines(
                &mut data,
                (i.hud.steering_angle, i.hud.active, i.hud.desire),
            );
            cluster_fields::normalize_corner(&mut data, false)?;
            if i.ev4_side_display {
                state
                    .side_radar
                    .apply_adrv1ea(&mut data, i.side_leads, i.speed)?;
                for (slot, target) in ["LR", "RR"].into_iter().zip(i.ev4_rear_display) {
                    let Some(target) = target else {
                        continue;
                    };
                    let detect = format!("{slot}_DETECT");
                    let distance = format!("{slot}_DETECT_DISTANCE");
                    if get(&data, &detect)? != 0. || get(&data, &distance)? != 0. {
                        continue;
                    }
                    set(
                        &mut data,
                        &[
                            (&detect, target.detect),
                            (&distance, target.distance),
                            (&format!("{slot}_DETECT_LATERAL"), target.lateral),
                        ],
                    );
                }
            }
            if side_view_ready {
                data.insert("HDA_MODE2".into(), 1.);
            }
            if i.lane_change_double {
                data.insert("AUTOLANECHANGE_MSG".into(), 3.);
            }
            let mut message = writer.frame("ADRV_0x1ea", i.bus.ecan, &data, counter)?;
            if hazard_request(i.hazard_mode, frame) {
                super::ccnc_display::set_raw_bits(&mut message, &[HAZARD_REQUEST_BIT], 1);
            }
            result.push(message);
        }
        if let Some(original) = source.ccnc162 {
            let mut data = original.clone();
            let counter = remove_counter(&mut data)?;
            cluster_fields::normalize_corner(&mut data, true)?;
            let front = get(&data, "FF_DETECT")?;
            if [1., 2.].contains(&front) {
                data.insert("FF_DETECT".into(), front + 2.);
            }
            cluster_fields::front_lead(&mut data, (i.leads, i.path, i.hud.enabled, i.hud_lateral))?;
            state
                .side_radar
                .apply(&mut data, i.front_radar_side, i.side_leads, i.speed)?;
            super::cluster_extras::ccnc162(&mut data, i.extras)?;
            if (i.lane_warnings[0] && !i.hud.blinker[0])
                || (i.lane_warnings[1] && !i.hud.blinker[1])
            {
                data.insert("VIBRATE".into(), 1.);
            }
            cluster_fields::hide_service_warning(&mut data);
            if i.debug > 0 {
                set(&mut data, &[("FAULT_LSS", 0.), ("FAULT_DAS", 0.)]);
            }
            let mut message = writer.frame("CCNC_0x162", i.bus.ecan, &data, counter)?;
            // CcncClusterDisplay: HDP icon while cruise or steering is engaged;
            // bit 188 has no DBC name, so checked clusters only.
            if i.hud.ccnc.display && i.hud.ccnc.non_dbc_car && (i.hud.enabled || i.hud.active) {
                super::ccnc_display::set_raw_bits(
                    &mut message,
                    &[super::ccnc_display::HDP_ICON_BIT],
                    1,
                );
            }
            result.push(message);
        }
    }
    if i.corner_radar > 0 && hda == 0. {
        let bytes = match frame % 500 {
            10 | 20 | 30 => Some([0., 0., 128., 138., 50., 48., 1., 0.]),
            40 | 50 | 60 => Some([255.; 8]),
            _ => None,
        };
        if let Some(bytes) = bytes {
            let data = bytes
                .into_iter()
                .enumerate()
                .map(|(index, value)| (format!("BYTE_{}", index + 1), value))
                .map(|(k, v)| (std::sync::Arc::<str>::from(k), v))
                .collect();
            result.push(writer.frame("NEW_MSG_4B9", i.bus.cam, &data, None)?);
        }
    }
    Ok(result)
}

pub struct LfaClusterAlert<'a> {
    pub dm_alert: u8,
    pub suppress: bool,
    pub lfa: Option<&'a Values>,
    pub mdps: Option<&'a Values>,
    pub scc: Option<&'a Values>,
    /// HDA_AutoSetSpdSta / UpdtSta / Val (cluster_extras).
    pub auto_set: Option<[f64; 3]>,
}

pub fn lfa_cluster(
    writer: &mut CanWriter,
    bus: CanBus,
    source: Option<&Values>,
    active: [bool; 2],
    alert: &LfaClusterAlert<'_>,
) -> Result<Vec<Frame>, Error> {
    let Some(original) = source else {
        return Ok(Vec::new());
    };
    let mut data = original.clone();
    let counter = remove_counter(&mut data)?;
    set(
        &mut data,
        &[
            ("HDA_CntrlModSta", if active[0] { 2. } else { 0. }),
            ("HDA_LFA_SymSta", if active[1] { 2. } else { 0. }),
        ],
    );
    if alert.suppress
        && active[1]
        && data.get("HDA_InfoPUDis") == Some(&3.)
        && data.get("HDA_InfoPUDis1") == Some(&0.)
        && data.get("HDA_LFA_WrnSnd") == Some(&0.)
        && alert
            .lfa
            .is_some_and(|v| v.get("FCA_SYSWARN") == Some(&1.) && v.get("VALUE63") == Some(&15.))
        && alert
            .mdps
            .is_some_and(|v| v.get("LKA_FAULT") == Some(&0.) && v.get("LFA2_FAULT") == Some(&0.))
        && alert
            .scc
            .is_some_and(|v| v.get("SysFailState") == Some(&0.))
    {
        data.insert("HDA_InfoPUDis".into(), 0.);
    }
    if (1..=3).contains(&alert.dm_alert)
        && data.get("HDA_InfoPUDis") == Some(&0.)
        && data.get("HDA_InfoPUDis1") == Some(&0.)
    {
        data.insert("HDA_InfoPUDis".into(), 5.);
    }
    super::cluster_extras::apply_auto_set(&mut data, alert.auto_set);
    Ok(vec![writer.frame(
        "LFAHDA_CLUSTER",
        bus.ecan,
        &data,
        counter,
    )?])
}

pub fn lfa_icon(
    writer: &mut CanWriter,
    bus: CanBus,
    source: Option<&Values>,
    active: [bool; 2],
    dm_alert: u8,
) -> Result<Vec<Frame>, Error> {
    let Some(original) = source else {
        return Ok(Vec::new());
    };
    let mut data = original.clone();
    let counter = remove_counter(&mut data)?;
    set(
        &mut data,
        &[
            (
                "LFA_ICON",
                if active[0] {
                    2.
                } else if active[1] {
                    1.
                } else {
                    0.
                },
            ),
            (
                "LKA_ICON",
                if active[0] {
                    4.
                } else if active[1] {
                    3.
                } else {
                    0.
                },
            ),
        ],
    );
    cluster_fields::hide_alerts(&mut data, false, 0, false)?;
    cluster_fields::driver_monitoring_alert(&mut data, dm_alert, original)?;
    Ok(vec![writer.frame(
        "ADRV_0x161",
        bus.ecan,
        &data,
        counter,
    )?])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::cluster_extras::ExtrasInput;
    use std::path::Path;

    fn writer() -> CanWriter {
        let dbc = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        CanWriter::new(&dbc).unwrap()
    }

    fn zero_msg(writer: &CanWriter, name: &str) -> Values {
        writer
            .packer
            .dbc
            .message(name)
            .unwrap()
            .signals
            .iter()
            .map(|signal| (std::sync::Arc::<str>::from(signal.name.as_str()), 0.))
            .collect()
    }

    fn signal_val(writer: &CanWriter, frame: &Frame, msg: &str, name: &str) -> f64 {
        let message = writer.packer.dbc.message(msg).unwrap();
        let signal = message.signals.iter().find(|s| s.name == name).unwrap();
        signal.physical(&signal.raw(&frame.data).unwrap()).unwrap()
    }

    #[test]
    fn adrv_1ea_encodes_lane_change_double_and_hazard_bit_104() {
        let mut writer = writer();
        let mut state = ClusterState::default();
        let adrv1ea = zero_msg(&writer, "ADRV_0x1ea");
        let extras = ExtrasInput {
            display: false,
            probe: None,
            nav: None,
            v_ego_kph: 0.,
            set_kph: 0.,
            cruise: false,
            fcw: false,
            lane_y: None,
            lane_probs: None,
            lane_change: false,
            second_lead: None,
        };
        let source = ClusterMessages {
            adrv1ea: Some(&adrv1ea),
            ..Default::default()
        };
        let mut input = ClusterInput {
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            flags: f::CANFD | f::CAMERA_SCC,
            hud: HudInput {
                frame: 5,
                ..Default::default()
            },
            main_mode: false,
            acc_mode: 0.,
            speed: 10.,
            stopping: false,
            interlock: false,
            button_name: "CRUISE_BUTTONS",
            lane_changing: 0,
            corner_radar: 0,
            debug: 0,
            leads: &[],
            path: (&[], &[]),
            hud_lateral: None,
            lane_warnings: [false; 2],
            scc_main_ready: false,
            can_timeout: false,
            motorway: false,
            gas_pressed: false,
            regen_braking: false,
            paddle_hold: false,
            model_present: false,
            hud_1ea_fresh: false,
            camera_hud_fresh: false,
            now_ns: None,
            can_now_ns: None,
            set_kph: 0.,
            v_ego_cluster: 10.,
            metric: true,
            front_radar_side: 0,
            side_leads: [None, None],
            extras: &extras,
            tunnel: false,
            lane_change_double: true,
            hazard_mode: 1,
            ev4_side_display: false,
            ev4_rear_display: [None, None],
        };

        let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
        assert_eq!(frames.len(), 1);
        let frame = &frames[0];
        assert_eq!(frame.address, 0x1ea);
        assert_eq!(
            signal_val(&writer, frame, "ADRV_0x1ea", "AUTOLANECHANGE_MSG"),
            3.
        );
        // Bit 104 = byte 13 bit 0, and checksum bytes 0..2 match hkg_can_fd_checksum.
        assert_eq!(frame.data[HAZARD_REQUEST_BIT / 8] & 1, 1);
        let expected_crc =
            super::super::cluster_buttons::checksum(frame.address, &frame.data).to_le_bytes();
        assert_eq!(&frame.data[..2], &expected_crc);

        // Mode 2 fast flash: on at frame 5 (5 % 30 < 20), off at frame 20 (20 % 30 >= 20).
        input.lane_change_double = false;
        input.hazard_mode = 2;
        input.hud.frame = 20;
        let off = messages(&mut writer, &mut state, &input, &source).unwrap();
        assert_eq!(
            signal_val(&writer, &off[0], "ADRV_0x1ea", "AUTOLANECHANGE_MSG"),
            0.
        );
        assert_eq!(off[0].data[HAZARD_REQUEST_BIT / 8] & 1, 0);
    }

    #[test]
    fn ev4_adrv_1ea_fills_empty_side_slots_and_preserves_stock_slots() {
        use crate::brands::hyundai::{ev4_rear_objects::RearDisplay, side_radar::SideLead};
        let mut writer = writer();
        let mut state = ClusterState::default();
        let mut adrv1ea = zero_msg(&writer, "ADRV_0x1ea");
        let adrv161 = zero_msg(&writer, "ADRV_0x161");
        let ccnc162 = zero_msg(&writer, "CCNC_0x162");
        // Stock RF slot populated (e.g., HDA active) must never be overwritten.
        adrv1ea.insert("RF_DETECT".into(), 1.);
        adrv1ea.insert("RF_DETECT_DISTANCE".into(), 22.5);
        adrv1ea.insert("RF_DETECT_LATERAL".into(), 2.9);
        let extras = ExtrasInput {
            display: false,
            probe: None,
            nav: None,
            v_ego_kph: 80.,
            set_kph: 80.,
            cruise: true,
            fcw: false,
            lane_y: None,
            lane_probs: None,
            lane_change: false,
            second_lead: None,
        };
        let source = ClusterMessages {
            adrv1ea: Some(&adrv1ea),
            adrv161: Some(&adrv161),
            ccnc162: Some(&ccnc162),
            ..Default::default()
        };
        let left = Some(SideLead {
            d_rel: 18.0,
            d_path: 3.2,
            v_lead: 22.0,
        });
        let right = Some(SideLead {
            d_rel: 11.0,
            d_path: -3.1,
            v_lead: 21.0,
        });
        let mut input = ClusterInput {
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            flags: f::CANFD | f::CAMERA_SCC,
            hud: HudInput {
                frame: 5,
                ev4: true,
                enabled: true,
                main_enabled: true,
                active: true,
                ..Default::default()
            },
            main_mode: true,
            acc_mode: 1.,
            speed: 22.,
            stopping: false,
            interlock: false,
            button_name: "CRUISE_BUTTONS",
            lane_changing: 0,
            corner_radar: 2,
            debug: 0,
            leads: &[],
            path: (&[], &[]),
            hud_lateral: None,
            lane_warnings: [false; 2],
            scc_main_ready: true,
            can_timeout: false,
            motorway: false,
            gas_pressed: false,
            regen_braking: false,
            paddle_hold: false,
            model_present: false,
            hud_1ea_fresh: false,
            camera_hud_fresh: false,
            now_ns: None,
            can_now_ns: None,
            set_kph: 80.,
            v_ego_cluster: 22.,
            metric: true,
            front_radar_side: 0,
            side_leads: [left, right],
            extras: &extras,
            tunnel: false,
            lane_change_double: false,
            hazard_mode: 0,
            ev4_side_display: true,
            ev4_rear_display: [
                Some(RearDisplay {
                    distance: 12.5,
                    lateral: 3.5,
                    detect: 1.0,
                }),
                Some(RearDisplay {
                    distance: 8.0,
                    lateral: 3.2,
                    detect: 2.0,
                }),
            ],
        };
        // First 2 frames warm up SideRadar hysteresis for LF; LR/RR show immediately.
        let mut last = None;
        for _ in 0..3 {
            last = messages(&mut writer, &mut state, &input, &source)
                .unwrap()
                .into_iter()
                .find(|f| f.address == 0x1ea);
        }
        let frame = last.unwrap();
        // HDA icon is on but camera HDA and side-view mode are off in the report.
        // Display fallback uses gray/standby, never a green/blinking lane-change mode.
        assert_eq!(signal_val(&writer, &frame, "ADRV_0x1ea", "HDA_MODE2"), 1.);
        assert_eq!(signal_val(&writer, &frame, "ADRV_0x1ea", "SET_ME_FF"), 0.);
        let crc = super::super::cluster_buttons::checksum(frame.address, &frame.data);
        assert_eq!(&frame.data[..2], &crc.to_le_bytes());
        assert_eq!(signal_val(&writer, &frame, "ADRV_0x1ea", "LF_DETECT"), 1.);
        assert!(
            (signal_val(&writer, &frame, "ADRV_0x1ea", "LF_DETECT_DISTANCE") - 18.0).abs() < 0.11
        );
        assert!(
            (signal_val(&writer, &frame, "ADRV_0x1ea", "LF_DETECT_LATERAL") - 3.2).abs() < 0.11
        );
        // Stock RF stays intact.
        assert_eq!(signal_val(&writer, &frame, "ADRV_0x1ea", "RF_DETECT"), 1.);
        assert!(
            (signal_val(&writer, &frame, "ADRV_0x1ea", "RF_DETECT_DISTANCE") - 22.5).abs() < 0.11
        );
        assert!(
            (signal_val(&writer, &frame, "ADRV_0x1ea", "RF_DETECT_LATERAL") - 2.9).abs() < 0.11
        );
        // Rear slots filled from EV4_RX_1DB..1DE + 0x1BA stage.
        assert_eq!(signal_val(&writer, &frame, "ADRV_0x1ea", "LR_DETECT"), 1.);
        assert!(
            (signal_val(&writer, &frame, "ADRV_0x1ea", "LR_DETECT_DISTANCE") - 12.5).abs() < 0.11
        );
        assert!(
            (signal_val(&writer, &frame, "ADRV_0x1ea", "LR_DETECT_LATERAL") - 3.5).abs() < 0.11
        );
        assert_eq!(signal_val(&writer, &frame, "ADRV_0x1ea", "RR_DETECT"), 2.);
        assert!(
            (signal_val(&writer, &frame, "ADRV_0x1ea", "RR_DETECT_DISTANCE") - 8.0).abs() < 0.11
        );
        assert!(
            (signal_val(&writer, &frame, "ADRV_0x1ea", "RR_DETECT_LATERAL") - 3.2).abs() < 0.11
        );

        let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
        let hud = frames.iter().find(|f| f.address == 0x161).unwrap();
        assert_eq!(signal_val(&writer, hud, "ADRV_0x161", "HDA_ICON"), 2.);
        assert_eq!(signal_val(&writer, hud, "ADRV_0x161", "CENTERLINE"), 1.);

        // Preserve every nonzero OEM state, including check/fault and reserved states.
        for mode in 1..=7 {
            let mut original = adrv1ea.clone();
            original.insert("HDA_MODE2".into(), f64::from(mode));
            original.insert("SET_ME_FF".into(), 0x24 as f64);
            let source = ClusterMessages {
                adrv1ea: Some(&original),
                ..source
            };
            let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
            let frame = frames.iter().find(|f| f.address == 0x1ea).unwrap();
            assert_eq!(
                signal_val(&writer, frame, "ADRV_0x1ea", "HDA_MODE2"),
                f64::from(mode)
            );
            assert_eq!(signal_val(&writer, frame, "ADRV_0x1ea", "SET_ME_FF"), 36.);
        }
        // Disengagement, invalid CAN/gear/brake readiness, interlock and other cars
        // must not manufacture a side-view display state or centerline.
        for gate in 0..6 {
            input.hud.enabled = gate != 0;
            input.hud.main_enabled = gate != 1;
            input.scc_main_ready = gate != 2;
            input.interlock = gate == 3;
            input.ev4_side_display = gate != 4;
            input.hud.ev4 = gate != 4;
            let source = ClusterMessages {
                ccnc162: if gate == 5 { None } else { Some(&ccnc162) },
                ..source
            };
            let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
            let frame = frames.iter().find(|f| f.address == 0x1ea).unwrap();
            let hud = frames.iter().find(|f| f.address == 0x161).unwrap();
            assert_eq!(
                signal_val(&writer, frame, "ADRV_0x1ea", "HDA_MODE2"),
                0.,
                "gate {gate}"
            );
            assert_eq!(
                signal_val(&writer, hud, "ADRV_0x161", "CENTERLINE"),
                0.,
                "gate {gate}"
            );
        }
        input.hud.enabled = true;
        input.hud.main_enabled = true;
        input.scc_main_ready = true;
        input.interlock = false;
        input.ev4_side_display = true;
        input.hud.ev4 = true;
        for fault in ["FAULT_HDA", "FAULT_LCA", "FAULT_SCC", "FAULT_DAS"] {
            let mut faults = ccnc162.clone();
            faults.insert(fault.into(), 1.);
            let source = ClusterMessages {
                ccnc162: Some(&faults),
                ..source
            };
            let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
            let frame = frames.iter().find(|f| f.address == 0x1ea).unwrap();
            assert_eq!(
                signal_val(&writer, frame, "ADRV_0x1ea", "HDA_MODE2"),
                0.,
                "{fault}"
            );
        }
    }
}
