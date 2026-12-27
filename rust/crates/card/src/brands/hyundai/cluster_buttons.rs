use super::{
    canfd_cluster::{keep_stock_scc_main, ClusterInput, ClusterMessages},
    wire::{get, values, CanWriter},
    Error,
};
use openpilot_can::Frame;

/// Continuous eligible stuck time before toggling camera-side MAIN (5 s at 100 Hz).
pub const HUD_RECOVERY_DWELL_FRAMES: u32 = 500;
/// Holdoff after any physical ALT2 button press (5 s at 100 Hz).
pub const HUD_RECOVERY_DRIVER_HOLD_FRAMES: u32 = 500;
/// Minimum interval between camera-side MAIN recovery toggles (60 s at 100 Hz).
pub const HUD_RECOVERY_COOLDOWN_FRAMES: u32 = 6000;
/// Maximum camera-side MAIN recovery attempts per stuck highway episode.
pub const HUD_RECOVERY_MAX_ATTEMPTS: u8 = 3;
/// Healthy `HDA_MODE2` (1..=4) duration required to reset the attempt budget (1 s).
pub const HUD_RECOVERY_HEALTHY_RESET_FRAMES: u32 = 100;
/// Off-motorway or disengaged duration required to reset the attempt budget (30 s).
pub const HUD_RECOVERY_OUTSIDE_RESET_FRAMES: u32 = 3000;
/// Minimum highway speed for camera-side MAIN recovery (10 m/s = 36 km/h).
pub const HUD_RECOVERY_MIN_SPEED: f64 = 10.0;
/// Maximum steering angle magnitude for camera-side MAIN recovery (deg).
pub const HUD_RECOVERY_MAX_STEER_DEG: f64 = 30.0;
/// Maximum real-time step between 50 Hz ticks before continuity timers reset (100 ms).
pub const HUD_RECOVERY_MAX_STEP_NS: u64 = 100_000_000;
/// Maximum unchanged CAN batch age (in 100 Hz frames) before cached inputs count as stale (150 ms).
pub const HUD_RECOVERY_CAN_STALL_FRAMES: u32 = 15;
/// Maximum unchanged CAN batch wall-clock age before cached inputs count as stale (150 ms).
pub const HUD_RECOVERY_CAN_STALL_NS: u64 = 150_000_000;

#[derive(Debug, Default)]
pub struct Alt2HudRecovery {
    last_frame: Option<u32>,
    last_now_ns: Option<u64>,
    last_can_now_ns: Option<u64>,
    last_can_progress_frame: Option<u32>,
    last_can_progress_ns: Option<u64>,
    last_driver_frame: Option<u32>,
    last_attempt_frame: Option<u32>,
    stuck_frames: u32,
    healthy_frames: u32,
    outside_frames: u32,
    attempts: u8,
    pulse_window: Option<u32>,
    reengage_pulse: Option<(u32, u8)>,
    suppress_scc_window: Option<u32>,
    pending_reengage: bool,
}

impl Alt2HudRecovery {
    fn camera_healthy(source: &ClusterMessages<'_>, camera_hud_fresh: bool) -> bool {
        camera_hud_fresh
            && source.scc.is_some_and(|data| {
                data.get("SysFailState") == Some(&0.) && data.get("InfoDisplay") != Some(&4.)
            })
            && source.adrv1ea.is_some_and(|data| {
                data.get("HDA_MODE2")
                    .is_some_and(|m| [0., 1., 2., 3., 4.].contains(m))
            })
            && source.ccnc162.is_some_and(|data| {
                ["FAULT_HDA", "FAULT_LCA", "FAULT_SCC", "FAULT_DAS"]
                    .iter()
                    .all(|name| data.get(*name) == Some(&0.))
            })
    }

    fn reengage_safe(
        i: &ClusterInput<'_>,
        source: &ClusterMessages<'_>,
        camera_hud_fresh: bool,
    ) -> bool {
        i.hud.ev4
            && i.scc_main_ready
            && !i.can_timeout
            && !i.interlock
            && !i.gas_pressed
            && !i.regen_braking
            && !i.hud.paddle
            && !i.paddle_hold
            && !i.stopping
            && i.speed.is_finite()
            && i.speed > 3.0
            && i.hud.steering_angle.is_finite()
            && i.hud.steering_angle.abs() < HUD_RECOVERY_MAX_STEER_DEG
            && i.model_present
            && !i.hud.ccnc.lane_change_active
            && !i.hud.blinker[0]
            && !i.hud.blinker[1]
            && i.hud.desire == 0
            && Self::camera_healthy(source, camera_hud_fresh)
    }

    fn base_eligible(
        i: &ClusterInput<'_>,
        source: &ClusterMessages<'_>,
        camera_hud_fresh: bool,
    ) -> bool {
        Self::reengage_safe(i, source, camera_hud_fresh)
            && i.hud.enabled
            && i.hud.main_enabled
            && i.motorway
            && i.speed >= HUD_RECOVERY_MIN_SPEED
            && source
                .lfahda
                .is_some_and(|data| data.get("HDA_OptUsmSta") == Some(&2.))
            && source
                .adrv1ea
                .is_some_and(|data| data.get("HDA_MODE2") == Some(&0.))
    }

    /// Observe one 50 Hz `CRUISE_BUTTONS_ALT2` tick and decide:
    /// `(recovery_button_code, suppress_other_scc_buttons_in_this_window)`.
    pub fn update(
        &mut self,
        i: &ClusterInput<'_>,
        source: &ClusterMessages<'_>,
        driver_pressed: bool,
        lfa_active: bool,
        want_main: bool,
    ) -> (u8, bool) {
        let frame = i.hud.frame;
        let mono_stalled = match (self.last_now_ns, i.now_ns) {
            (Some(prev), Some(now)) => now < prev || now - prev > HUD_RECOVERY_MAX_STEP_NS,
            _ => false,
        };
        if let Some(now) = i.now_ns {
            self.last_now_ns = Some(now);
        }
        let dt = match self.last_frame {
            Some(prev) if frame < prev => {
                // Non-monotonic / wrapped frame: clear continuity timers without
                // lifting the attempt cap, cooldown, driver holdoff, or pending_reengage.
                self.stuck_frames = 0;
                self.healthy_frames = 0;
                self.outside_frames = 0;
                self.pulse_window = None;
                self.reengage_pulse = None;
                self.suppress_scc_window = None;
                if self.last_driver_frame.is_some() {
                    self.last_driver_frame = Some(frame);
                }
                if self.last_attempt_frame.is_some() {
                    self.last_attempt_frame = Some(frame);
                }
                0
            }
            Some(prev) if frame - prev > 10 || mono_stalled => {
                // A forward gap >100 ms or real loop stall breaks continuous observation.
                self.stuck_frames = 0;
                self.healthy_frames = 0;
                self.outside_frames = 0;
                self.pulse_window = None;
                self.reengage_pulse = None;
                0
            }
            Some(prev) => frame - prev,
            None => 2,
        };
        self.last_frame = Some(frame);

        let batch_live = match i.can_now_ns {
            None => true,
            Some(0) => false,
            Some(can_now) => match self.last_can_now_ns {
                Some(prev) if can_now < prev => {
                    self.last_can_now_ns = Some(can_now);
                    self.last_can_progress_frame = Some(frame);
                    self.last_can_progress_ns = i.now_ns;
                    self.stuck_frames = 0;
                    self.healthy_frames = 0;
                    self.outside_frames = 0;
                    self.pulse_window = None;
                    self.reengage_pulse = None;
                    false
                }
                Some(prev) if can_now == prev => {
                    let frame_ok = self.last_can_progress_frame.is_some_and(|f| {
                        frame >= f && frame - f <= HUD_RECOVERY_CAN_STALL_FRAMES
                    });
                    let ns_ok = match (self.last_can_progress_ns, i.now_ns) {
                        (Some(prev_ns), Some(now)) => {
                            now >= prev_ns && now - prev_ns <= HUD_RECOVERY_CAN_STALL_NS
                        }
                        _ => true,
                    };
                    frame_ok && ns_ok
                }
                _ => {
                    self.last_can_now_ns = Some(can_now);
                    self.last_can_progress_frame = Some(frame);
                    self.last_can_progress_ns = i.now_ns;
                    true
                }
            },
        };
        let hud_1ea_fresh = i.hud_1ea_fresh && batch_live;
        let camera_hud_fresh = i.camera_hud_fresh && batch_live;

        let window = frame / 200;
        let sub = frame % 200;
        let in_window = sub > 20 && sub <= 26;
        let at_window_start = sub > 20 && sub <= 22;

        if self.suppress_scc_window.is_some_and(|w| w != window) {
            self.suppress_scc_window = None;
        }
        // Only clear pending_reengage on fresh, fault-free CAN confirmation that
        // camera MAIN (and active ACCMode 1/2 when engaged) has finished restoring.
        if self.pending_reengage
            && self.suppress_scc_window != Some(window)
            && Self::camera_healthy(source, camera_hud_fresh)
            && i.main_mode
            && (!i.hud.enabled || [1., 2.].contains(&i.acc_mode))
        {
            self.pending_reengage = false;
        }

        // Track attempt-budget resets independently of eligibility, requiring fresh 0x1ea.
        let hud_healthy = hud_1ea_fresh
            && source.adrv1ea.is_some_and(|data| {
                data.get("HDA_MODE2")
                    .is_some_and(|m| [1., 2., 3., 4.].contains(m))
            });
        if hud_healthy {
            self.healthy_frames = self.healthy_frames.saturating_add(dt);
            if self.healthy_frames >= HUD_RECOVERY_HEALTHY_RESET_FRAMES {
                self.attempts = 0;
            }
        } else {
            self.healthy_frames = 0;
        }

        if !i.motorway || !i.hud.enabled {
            self.outside_frames = self.outside_frames.saturating_add(dt);
            if self.outside_frames >= HUD_RECOVERY_OUTSIDE_RESET_FRAMES {
                self.attempts = 0;
            }
        } else {
            self.outside_frames = 0;
        }

        if driver_pressed {
            self.last_driver_frame = Some(frame);
            self.stuck_frames = 0;
            self.pulse_window = None;
            self.reengage_pulse = None;
            return (
                0,
                self.suppress_scc_window == Some(window) || self.pending_reengage,
            );
        }

        let driver_ready = self
            .last_driver_frame
            .is_none_or(|last| frame - last >= HUD_RECOVERY_DRIVER_HOLD_FRAMES);
        let eligible =
            Self::base_eligible(i, source, camera_hud_fresh) && i.main_mode && i.acc_mode == 1.;

        // Continue an already-started OFF pulse through its 22..=26 window
        // unless conditions drop or the camera already toggled MAIN off.
        if let Some(active_window) = self.pulse_window {
            if active_window == window && in_window && eligible && driver_ready && !lfa_active {
                return (8, true);
            }
            self.pulse_window = None;
        }

        // After recovery initiates MAIN OFF, gate both follow-up MAIN ON (8) and
        // follow-up ACC SET (2) on safe conditions and never switch codes mid-window.
        if self.pending_reengage {
            self.stuck_frames = 0;
            let desired = if !i.main_mode {
                if want_main { 8 } else { 0 }
            } else if i.hud.enabled && [0., 4.].contains(&i.acc_mode) {
                2
            } else {
                0
            };
            let allowed = desired != 0
                && !lfa_active
                && driver_ready
                && Self::reengage_safe(i, source, camera_hud_fresh);
            if let Some((active_window, active_btn)) = self.reengage_pulse {
                if active_window == window && in_window && allowed && desired == active_btn {
                    return (active_btn, true);
                }
                self.reengage_pulse = None;
            } else if self.suppress_scc_window != Some(window) && at_window_start && allowed {
                self.reengage_pulse = Some((window, desired));
                self.suppress_scc_window = Some(window);
                return (desired, true);
            }
            return (0, true);
        }

        let suppress_scc = self.suppress_scc_window == Some(window);

        if !eligible {
            self.stuck_frames = 0;
            return (0, suppress_scc);
        }

        self.stuck_frames = self.stuck_frames.saturating_add(dt);
        let cooldown_ready = self
            .last_attempt_frame
            .is_none_or(|last| frame - last >= HUD_RECOVERY_COOLDOWN_FRAMES);

        if !lfa_active
            && driver_ready
            && at_window_start
            && self.stuck_frames >= HUD_RECOVERY_DWELL_FRAMES
            && cooldown_ready
            && self.attempts < HUD_RECOVERY_MAX_ATTEMPTS
        {
            self.pulse_window = Some(window);
            self.suppress_scc_window = Some(window);
            self.pending_reengage = true;
            self.last_attempt_frame = Some(frame);
            self.attempts = self.attempts.saturating_add(1);
            self.stuck_frames = 0;
            return (8, true);
        }

        (0, suppress_scc)
    }
}

pub(super) fn checksum(address: u32, data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for byte in data
        .iter()
        .skip(2)
        .chain(address.to_le_bytes().iter().take(2))
    {
        crc ^= u16::from(*byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc ^ match data.len() {
        8 => 0x5f29,
        16 => 0x041d,
        24 => 0x819d,
        32 => 0x9f5b,
        _ => 0,
    }
}

pub fn alt2_request(
    writer: &mut CanWriter,
    recovery: &mut Alt2HudRecovery,
    i: &ClusterInput<'_>,
    source: &ClusterMessages<'_>,
) -> Result<Frame, Error> {
    let original = source
        .buttons_alt2
        .ok_or_else(|| Error::Signal("CRUISE_BUTTONS_ALT2".into()))?;
    let driver_pressed = get(original, "LFA_BTN")? != 0. || get(original, "CRUISE_BUTTONS")? != 0.;
    let mut lfa = 0.;
    let mut button = 0.;
    if !driver_pressed {
        let lfa_off = match source.lfahda {
            Some(data) => get(data, "HDA_LFA_SymSta")? == 0.,
            None => false,
        };
        if lfa_off && !i.hud.frame.is_multiple_of(200) && i.hud.frame % 200 < 12 {
            lfa = 1.;
        }
    }
    let want_main = i.hud.enabled || keep_stock_scc_main(i, source);
    let (recovery_btn, suppress_scc_window) =
        recovery.update(i, source, driver_pressed, lfa != 0., want_main);
    if !driver_pressed && want_main && !i.interlock && lfa == 0. {
        let pulse = i.hud.frame % 200 > 20 && i.hud.frame % 200 <= 26 && i.speed > 3.;
        if recovery_btn != 0 {
            button = f64::from(recovery_btn);
        } else if !suppress_scc_window {
            if !i.main_mode {
                button = if pulse { 8. } else { 0. };
            } else if i.hud.enabled && [0., 4.].contains(&i.acc_mode) {
                button = if pulse { 2. } else { 0. };
            } else if i.hud.enabled
                && source
                    .scc
                    .is_some_and(|data| data.get("InfoDisplay") == Some(&4.))
                && !i.stopping
            {
                button = if i.hud.frame % 30 > 10 && i.hud.frame % 30 <= 16 {
                    2.
                } else {
                    0.
                };
            }
        }
    }
    let mut frame = writer.frame(
        "CRUISE_BUTTONS_ALT2",
        i.bus.cam,
        &values(&[("LFA_BTN", lfa), ("CRUISE_BUTTONS", button)]),
        None,
    )?;
    let checked = checksum(frame.address, &frame.data).to_le_bytes();
    frame
        .data
        .get_mut(..2)
        .ok_or(Error::Numeric)?
        .copy_from_slice(&checked);
    Ok(frame)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{
        bus::CanBus,
        cluster_extras::ExtrasInput,
        cluster_hud::HudInput,
        flags as f,
        wire::{values, Values},
    };
    use std::path::Path;

    fn writer() -> CanWriter {
        let dbc = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        CanWriter::new(&dbc).unwrap()
    }

    struct Fixture {
        buttons_alt2: Values,
        lfahda: Values,
        adrv1ea: Values,
        ccnc162: Values,
        scc: Values,
    }

    fn extras() -> ExtrasInput {
        ExtrasInput {
            display: false,
            probe: None,
            nav: None,
            v_ego_kph: 90.,
            set_kph: 90.,
            cruise: true,
            fcw: false,
            lane_y: None,
            lane_probs: None,
            lane_change: false,
            second_lead: None,
        }
    }

    fn highway_input(extras: &ExtrasInput) -> ClusterInput<'_> {
        ClusterInput {
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            flags: f::CANFD | f::CAMERA_SCC,
            hud: HudInput {
                frame: 0,
                ev4: true,
                enabled: true,
                main_enabled: true,
                active: true,
                steering_angle: 2.0,
                ..Default::default()
            },
            main_mode: true,
            acc_mode: 1.,
            speed: 25.0,
            stopping: false,
            interlock: false,
            button_name: "CRUISE_BUTTONS_ALT",
            lane_changing: 0,
            corner_radar: 2,
            debug: 0,
            leads: &[],
            path: (&[], &[]),
            hud_lateral: None,
            lane_warnings: [false; 2],
            scc_main_ready: true,
            can_timeout: false,
            motorway: true,
            gas_pressed: false,
            regen_braking: false,
            paddle_hold: false,
            model_present: true,
            hud_1ea_fresh: true,
            camera_hud_fresh: true,
            now_ns: None,
            can_now_ns: None,
            set_kph: 90.,
            v_ego_cluster: 25.0,
            metric: true,
            front_radar_side: 0,
            side_leads: [None, None],
            extras,
            tunnel: false,
            lane_change_double: false,
            hazard_mode: 0,
            ev4_side_display: true,
            ev4_rear_display: [None, None],
        }
    }

    impl Fixture {
        fn highway_stuck(lfa_sym: f64, hda_cntrl: f64) -> Self {
            Self {
                buttons_alt2: values(&[("LFA_BTN", 0.), ("CRUISE_BUTTONS", 0.)]),
                lfahda: values(&[
                    ("HDA_OptUsmSta", 2.),
                    ("HDA_CntrlModSta", hda_cntrl),
                    ("HDA_LFA_SymSta", lfa_sym),
                ]),
                adrv1ea: values(&[("HDA_MODE2", 0.)]),
                ccnc162: values(&[
                    ("FAULT_LSS", 1.), // normal when openpilot suppresses LKAS
                    ("FAULT_HDA", 0.),
                    ("FAULT_LCA", 0.),
                    ("FAULT_SCC", 0.),
                    ("FAULT_DAS", 0.),
                ]),
                scc: values(&[("SysFailState", 0.), ("InfoDisplay", 0.)]),
            }
        }

        fn source(&self) -> ClusterMessages<'_> {
            ClusterMessages {
                buttons_alt2: Some(&self.buttons_alt2),
                lfahda: Some(&self.lfahda),
                adrv1ea: Some(&self.adrv1ea),
                ccnc162: Some(&self.ccnc162),
                scc: Some(&self.scc),
                ..Default::default()
            }
        }
    }

    fn byte10(
        writer: &mut CanWriter,
        recovery: &mut Alt2HudRecovery,
        input: &mut ClusterInput<'_>,
        source: &ClusterMessages<'_>,
        frame: u32,
    ) -> u8 {
        input.hud.frame = frame;
        let frame_out = alt2_request(writer, recovery, input, source).unwrap();
        assert_eq!(frame_out.address, 0x10b);
        assert_eq!(frame_out.bus, 2);
        assert_eq!(frame_out.data.len(), 16);
        let crc = checksum(frame_out.address, &frame_out.data).to_le_bytes();
        assert_eq!(&frame_out.data[..2], &crc);
        assert!(frame_out.data[2..10].iter().all(|&b| b == 0));
        assert!(frame_out.data[11..].iter().all(|&b| b == 0));
        frame_out.data[10]
    }

    #[test]
    fn highway_stuck_hud_toggles_camera_main_after_dwell_for_both_case_a_and_b() {
        let mut writer = writer();
        let ex = extras();
        for (lfa_sym, hda_cntrl) in [(0., 0.), (2., 2.)] {
            let fx = Fixture::highway_stuck(lfa_sym, hda_cntrl);
            let mut input = highway_input(&ex);
            let source = fx.source();
            let mut recovery = Alt2HudRecovery::default();

            let mut main_frames = Vec::new();
            let mut lfa_frames = Vec::new();
            for frame in (0..=800).step_by(2) {
                let b = byte10(&mut writer, &mut recovery, &mut input, &source, frame);
                if b == 8 {
                    main_frames.push(frame);
                } else if b == 0x80 {
                    lfa_frames.push(frame);
                } else {
                    assert_eq!(b, 0, "unexpected button byte {b:#x} at frame {frame}");
                }
            }
            assert_eq!(main_frames, vec![622, 624, 626]);
            if lfa_sym == 0. {
                assert!(!lfa_frames.is_empty());
                assert!(lfa_frames.iter().all(|f| f % 200 < 12));
            } else {
                assert!(lfa_frames.is_empty());
            }
        }
    }

    #[test]
    fn early_camera_main_drop_suppresses_same_window_reengage_until_next_window() {
        let mut writer = writer();
        let ex = extras();
        let fx = Fixture::highway_stuck(2., 2.);
        let mut input = highway_input(&ex);
        let source = fx.source();
        let mut recovery = Alt2HudRecovery::default();

        for frame in (0..=620).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, frame), 0);
        }
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, 622), 8);
        // Camera acknowledges MAIN OFF before tick 624.
        input.main_mode = false;
        input.acc_mode = 0.;
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, 624), 0);
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, 626), 0);
        // Next 2 s window cleanly turns camera MAIN back ON.
        let mut reengage = Vec::new();
        for frame in (628..=830).step_by(2) {
            let b = byte10(&mut writer, &mut recovery, &mut input, &source, frame);
            if b == 8 {
                reengage.push(frame);
            } else {
                assert_eq!(b, 0);
            }
        }
        assert_eq!(reengage, vec![822, 824, 826]);
    }

    #[test]
    fn recovery_respects_all_safety_and_context_gates() {
        let mut writer = writer();
        let ex = extras();
        let gates = [
            "not_ev4",
            "not_motorway",
            "disabled",
            "main_disabled",
            "not_scc_main_ready",
            "can_timeout",
            "interlock",
            "gas_pressed",
            "regen_braking",
            "paddle",
            "paddle_hold",
            "stopping",
            "slow",
            "speed_nan",
            "steer_high",
            "steer_nan",
            "missing_model",
            "lane_change_active",
            "left_blinker",
            "right_blinker",
            "desire",
            "stale_camera_hud",
            "acc_mode_2",
            "sys_fail",
            "info_display_4",
            "hda_opt_off",
            "hda_mode2_nonzero",
            "hda_mode2_warn_5",
            "fault_hda",
            "fault_lca",
            "fault_scc",
            "fault_das",
            "missing_1ea",
            "missing_162",
            "missing_lfahda",
            "missing_scc",
        ];
        for gate in gates {
            let mut fx = Fixture::highway_stuck(2., 2.);
            let mut input = highway_input(&ex);
            let mut drop_1ea = false;
            let mut drop_162 = false;
            let mut drop_lfahda = false;
            let mut drop_scc = false;
            match gate {
                "not_ev4" => input.hud.ev4 = false,
                "not_motorway" => input.motorway = false,
                "disabled" => input.hud.enabled = false,
                "main_disabled" => input.hud.main_enabled = false,
                "not_scc_main_ready" => input.scc_main_ready = false,
                "can_timeout" => input.can_timeout = true,
                "interlock" => input.interlock = true,
                "gas_pressed" => input.gas_pressed = true,
                "regen_braking" => input.regen_braking = true,
                "paddle" => input.hud.paddle = true,
                "paddle_hold" => input.paddle_hold = true,
                "stopping" => input.stopping = true,
                "slow" => input.speed = 9.9,
                "speed_nan" => input.speed = f64::NAN,
                "steer_high" => input.hud.steering_angle = -30.0,
                "steer_nan" => input.hud.steering_angle = f64::NAN,
                "missing_model" => input.model_present = false,
                "lane_change_active" => input.hud.ccnc.lane_change_active = true,
                "left_blinker" => input.hud.blinker = [true, false],
                "right_blinker" => input.hud.blinker = [false, true],
                "desire" => input.hud.desire = 3,
                "stale_camera_hud" => input.camera_hud_fresh = false,
                "acc_mode_2" => input.acc_mode = 2.,
                "sys_fail" => {
                    fx.scc.insert("SysFailState".into(), 1.);
                }
                "info_display_4" => {
                    fx.scc.insert("InfoDisplay".into(), 4.);
                }
                "hda_opt_off" => {
                    fx.lfahda.insert("HDA_OptUsmSta".into(), 1.);
                }
                "hda_mode2_nonzero" => {
                    fx.adrv1ea.insert("HDA_MODE2".into(), 2.);
                }
                "hda_mode2_warn_5" => {
                    fx.adrv1ea.insert("HDA_MODE2".into(), 5.);
                }
                "fault_hda" => {
                    fx.ccnc162.insert("FAULT_HDA".into(), 1.);
                }
                "fault_lca" => {
                    fx.ccnc162.insert("FAULT_LCA".into(), 1.);
                }
                "fault_scc" => {
                    fx.ccnc162.insert("FAULT_SCC".into(), 1.);
                }
                "fault_das" => {
                    fx.ccnc162.insert("FAULT_DAS".into(), 1.);
                }
                "missing_1ea" => drop_1ea = true,
                "missing_162" => drop_162 = true,
                "missing_lfahda" => drop_lfahda = true,
                "missing_scc" => drop_scc = true,
                _ => unreachable!(),
            }
            let source = ClusterMessages {
                buttons_alt2: Some(&fx.buttons_alt2),
                lfahda: (!drop_lfahda).then_some(&fx.lfahda),
                adrv1ea: (!drop_1ea).then_some(&fx.adrv1ea),
                ccnc162: (!drop_162).then_some(&fx.ccnc162),
                scc: (!drop_scc).then_some(&fx.scc),
                ..Default::default()
            };
            let mut recovery = Alt2HudRecovery::default();
            for frame in (0..=1000).step_by(2) {
                let b = byte10(&mut writer, &mut recovery, &mut input, &source, frame);
                assert_ne!(b, 8, "gate {gate} unexpectedly pulsed MAIN at frame {frame}");
            }
        }
    }

    #[test]
    fn driver_press_holds_off_and_aborts_active_pulse() {
        let mut writer = writer();
        let ex = extras();
        let mut fx = Fixture::highway_stuck(2., 2.);
        let mut input = highway_input(&ex);
        let mut recovery = Alt2HudRecovery::default();

        for frame in (0..=500).step_by(2) {
            let source = fx.source();
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, frame), 0);
        }
        // Driver presses RES at frame 502: resets dwell and starts 5 s holdoff.
        fx.buttons_alt2.insert("CRUISE_BUTTONS".into(), 1.);
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 502), 0);
        fx.buttons_alt2.insert("CRUISE_BUTTONS".into(), 0.);

        // Must stay quiet through 502 + 498 = 1000; first eligible start is 1022.
        let mut fired = Vec::new();
        for frame in (504..=1030).step_by(2) {
            let b = byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame);
            if b == 8 {
                fired.push(frame);
                if frame == 1022 {
                    // Driver presses GAP mid-pulse at 1024: aborts immediately.
                    fx.buttons_alt2.insert("CRUISE_BUTTONS".into(), 3.);
                }
            }
            if frame == 1024 {
                assert_eq!(b, 0);
                fx.buttons_alt2.insert("CRUISE_BUTTONS".into(), 0.);
            }
        }
        assert_eq!(fired, vec![1022]);
    }

    #[test]
    fn cooldown_max_attempts_and_reset_rules() {
        let mut writer = writer();
        let ex = extras();
        let mut fx = Fixture::highway_stuck(2., 2.);
        let mut input = highway_input(&ex);
        let mut recovery = Alt2HudRecovery::default();

        let mut starts = Vec::new();
        let mut prev = 0u8;
        for frame in (0..=25000).step_by(2) {
            let b = byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame);
            if b == 8 && prev == 0 {
                starts.push(frame);
            }
            prev = b;
        }
        assert_eq!(starts, vec![622, 6622, 12622]);

        // HDA_MODE2 == 5 (warning) must not reset the 3-attempt cap.
        fx.adrv1ea.insert("HDA_MODE2".into(), 5.);
        for frame in (25002..=25400).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }
        fx.adrv1ea.insert("HDA_MODE2".into(), 0.);
        for frame in (25402..=26500).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }

        // Healthy HDA_MODE2 == 2 for 1 s resets attempts and allows a fresh attempt after dwell.
        fx.adrv1ea.insert("HDA_MODE2".into(), 2.);
        for frame in (26502..=26602).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }
        fx.adrv1ea.insert("HDA_MODE2".into(), 0.);
        let mut after_healthy = Vec::new();
        for frame in (26604..=27300).step_by(2) {
            if byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame) == 8 {
                after_healthy.push(frame);
            }
        }
        assert_eq!(after_healthy, vec![27222, 27224, 27226]);

        // Exhaust again, then leave motorway for 30 s to reset attempts.
        let mut extra_starts = 0;
        prev = 0;
        for frame in (27302..=45000).step_by(2) {
            let b = byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame);
            if b == 8 && prev == 0 {
                extra_starts += 1;
            }
            prev = b;
        }
        assert_eq!(extra_starts, 2); // attempts 2 and 3

        // Short 5 s non-motorway blip does not reset cap.
        input.motorway = false;
        for frame in (45002..=45500).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }
        input.motorway = true;
        for frame in (45502..=46500).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }

        // Full 30 s off-motorway resets cap.
        input.motorway = false;
        for frame in (46502..=49502).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }
        input.motorway = true;
        let mut after_outside = Vec::new();
        for frame in (49504..=50300).step_by(2) {
            if byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame) == 8 {
                after_outside.push(frame);
            }
        }
        assert_eq!(after_outside, vec![50022, 50024, 50026]);
    }

    #[test]
    fn dwell_reaching_threshold_mid_window_waits_for_full_next_window() {
        let mut writer = writer();
        let ex = extras();
        let fx = Fixture::highway_stuck(2., 2.);
        let mut input = highway_input(&ex);
        let source = fx.source();
        let mut recovery = Alt2HudRecovery::default();

        // Start eligible at frame 126 so stuck_frames hits 500 at frame 624 (mid-window!).
        let mut fired = Vec::new();
        for frame in (126..=900).step_by(2) {
            let b = byte10(&mut writer, &mut recovery, &mut input, &source, frame);
            if b == 8 {
                fired.push(frame);
            }
        }
        assert_eq!(fired, vec![822, 824, 826]);
    }

    #[test]
    fn early_acc_mode_or_info_display_drop_does_not_emit_set_in_same_window() {
        let mut writer = writer();
        let ex = extras();
        for scenario in ["acc_0", "acc_4", "info_4"] {
            let mut fx = Fixture::highway_stuck(2., 2.);
            let mut input = highway_input(&ex);
            let mut recovery = Alt2HudRecovery::default();

            // Start dwell at frame 200 so recovery fires in window 4 (822..=826),
            // where 824 % 30 == 14 and 826 % 30 == 16 overlap the InfoDisplay==4 SET window.
            for frame in (200..=820).step_by(2) {
                assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
            }
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 822), 8);
            match scenario {
                "acc_0" => input.acc_mode = 0.,
                "acc_4" => input.acc_mode = 4.,
                "info_4" => {
                    fx.scc.insert("InfoDisplay".into(), 4.);
                }
                _ => unreachable!(),
            }
            // Must emit neutral 0 for the rest of window 4 instead of back-to-back SET (2).
            assert_eq!(
                byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 824),
                0,
                "{scenario}"
            );
            assert_eq!(
                byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 826),
                0,
                "{scenario}"
            );
        }
    }

    #[test]
    fn recovery_reengage_main_on_blocks_unsafe_conditions_and_resumes_when_safe() {
        let mut writer = writer();
        let ex = extras();
        let cases = [
            "brake_or_can_invalid",
            "can_timeout",
            "blinker",
            "lane_change",
            "desire",
            "gas",
            "regen",
            "paddle",
            "paddle_hold",
            "stopping",
            "steer_high",
            "missing_model",
            "driver_hold",
            "stale_camera_hud",
            "sys_fail",
            "fault_scc",
            "hda_mode2_warn_5",
        ];
        for case in cases {
            let mut fx = Fixture::highway_stuck(2., 2.);
            let mut input = highway_input(&ex);
            let mut recovery = Alt2HudRecovery::default();

            for frame in (0..=620).step_by(2) {
                assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
            }
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 622), 8);
            input.main_mode = false;
            input.acc_mode = 0.;
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 624), 0);
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 626), 0);

            match case {
                "brake_or_can_invalid" => input.scc_main_ready = false,
                "can_timeout" => input.can_timeout = true,
                "blinker" => input.hud.blinker[0] = true,
                "lane_change" => input.hud.ccnc.lane_change_active = true,
                "desire" => input.hud.desire = 3,
                "gas" => input.gas_pressed = true,
                "regen" => input.regen_braking = true,
                "paddle" => input.hud.paddle = true,
                "paddle_hold" => input.paddle_hold = true,
                "stopping" => input.stopping = true,
                "steer_high" => input.hud.steering_angle = 30.0,
                "missing_model" => input.model_present = false,
                "driver_hold" => {
                    fx.buttons_alt2.insert("CRUISE_BUTTONS".into(), 1.);
                    assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 700), 0);
                    fx.buttons_alt2.insert("CRUISE_BUTTONS".into(), 0.);
                }
                "stale_camera_hud" => input.camera_hud_fresh = false,
                "sys_fail" => {
                    fx.scc.insert("SysFailState".into(), 1.);
                }
                "fault_scc" => {
                    fx.ccnc162.insert("FAULT_SCC".into(), 1.);
                }
                "hda_mode2_warn_5" => {
                    fx.adrv1ea.insert("HDA_MODE2".into(), 5.);
                }
                _ => unreachable!(),
            }

            // Must NOT emit MAIN ON (8) in window 4 while unsafe or within driver holdoff.
            for frame in (628..=860).step_by(2) {
                if case == "driver_hold" && frame <= 700 {
                    continue;
                }
                assert_eq!(
                    byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame),
                    0,
                    "{case} leaked MAIN ON at frame {frame}"
                );
            }

            // Clear blocker (also test exiting motorway does not deadlock re-engage).
            input.scc_main_ready = true;
            input.can_timeout = false;
            input.hud.blinker = [false, false];
            input.hud.ccnc.lane_change_active = false;
            input.hud.desire = 0;
            input.gas_pressed = false;
            input.regen_braking = false;
            input.hud.paddle = false;
            input.paddle_hold = false;
            input.stopping = false;
            input.hud.steering_angle = 1.0;
            input.model_present = true;
            input.camera_hud_fresh = true;
            input.motorway = false;
            fx.scc.insert("SysFailState".into(), 0.);
            fx.ccnc162.insert("FAULT_SCC".into(), 0.);
            fx.adrv1ea.insert("HDA_MODE2".into(), 0.);

            let end_frame = if case == "driver_hold" { 1230 } else { 1030 };
            let mut resumed = Vec::new();
            for frame in (862..=end_frame).step_by(2) {
                if byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame) == 8 {
                    resumed.push(frame);
                }
            }
            let expected = if case == "driver_hold" {
                vec![1222, 1224, 1226]
            } else {
                vec![1022, 1024, 1026]
            };
            assert_eq!(resumed, expected, "{case}");
        }
    }

    #[test]
    fn early_main_rise_during_reengage_suppresses_same_window_set() {
        let mut writer = writer();
        let ex = extras();
        let fx = Fixture::highway_stuck(2., 2.);
        let mut input = highway_input(&ex);
        let source = fx.source();
        let mut recovery = Alt2HudRecovery::default();

        for frame in (0..=620).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, frame), 0);
        }
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, 622), 8);
        input.main_mode = false;
        input.acc_mode = 0.;
        for frame in (624..=820).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, frame), 0);
        }
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, 822), 8);
        // Camera flips MainMode_ACC back ON mid-window while ACCMode is still 0.
        input.main_mode = true;
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, 824), 0);
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, 826), 0);
        // Next window keeps pending_reengage active until ACCMode restores:
        // unsafe condition (brake/CAN timeout) must block SET (2) at 1022..=1026.
        input.can_timeout = true;
        for frame in (828..=1030).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, frame), 0);
        }
        // Once safe again, gated SET (2) fires cleanly in window 6 (1222..=1226).
        input.can_timeout = false;
        let mut sets = Vec::new();
        for frame in (1032..=1230).step_by(2) {
            if byte10(&mut writer, &mut recovery, &mut input, &source, frame) == 2 {
                sets.push(frame);
            }
        }
        assert_eq!(sets, vec![1222, 1224, 1226]);
    }

    #[test]
    fn stale_cached_main_on_across_window_boundary_cannot_clear_pending_reengage() {
        let mut writer = writer();
        let ex = extras();
        let fx = Fixture::highway_stuck(2., 2.);
        let mut input = highway_input(&ex);
        let source = fx.source();
        let mut recovery = Alt2HudRecovery::default();

        for frame in (0..=620).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, frame), 0);
        }
        assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, 622), 8);
        // CAN goes stale before window 4 with cached MainMode_ACC still true.
        input.camera_hud_fresh = false;
        for frame in (624..=800).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, frame), 0);
        }
        // Delayed MainMode_ACC=0 arrives at 802 while brake is pressed (scc_main_ready=false).
        input.camera_hud_fresh = true;
        input.main_mode = false;
        input.acc_mode = 0.;
        input.scc_main_ready = false;
        for frame in (802..=830).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &source, frame), 0);
        }
    }

    #[test]
    fn acc_mode_3_fault_or_info_display_4_cannot_clear_pending_reengage() {
        let mut writer = writer();
        let ex = extras();
        for case in ["acc_mode_3_fault", "info_display_4"] {
            let mut fx = Fixture::highway_stuck(2., 2.);
            let mut input = highway_input(&ex);
            let mut recovery = Alt2HudRecovery::default();

            for frame in (0..=620).step_by(2) {
                assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
            }
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 622), 8);
            input.main_mode = false;
            input.acc_mode = 0.;
            for frame in (624..=820).step_by(2) {
                assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
            }
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), 822), 8);
            input.main_mode = true;
            if case == "acc_mode_3_fault" {
                input.acc_mode = 3.;
                fx.scc.insert("SysFailState".into(), 1.);
            } else {
                input.acc_mode = 1.;
                fx.scc.insert("InfoDisplay".into(), 4.);
                fx.adrv1ea.insert("HDA_MODE2".into(), 5.);
            }
            for frame in (824..=1000).step_by(2) {
                assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
            }
            // Pending must still be latched: subsequent ACCMode=0 or InfoDisplay=4 under brake must emit 0.
            input.scc_main_ready = false;
            if case == "acc_mode_3_fault" {
                input.acc_mode = 0.;
                fx.scc.insert("SysFailState".into(), 0.);
            }
            for frame in (1002..=1030).step_by(2) {
                assert_eq!(
                    byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame),
                    0,
                    "{case} leaked button at frame {frame}"
                );
            }
        }
    }

    #[test]
    fn real_loop_stall_and_frozen_can_batch_fail_closed_while_boottime_offset_works() {
        let mut writer = writer();
        let ex = extras();
        let mut fx = Fixture::highway_stuck(2., 2.);
        let mut input = highway_input(&ex);
        let mut recovery = Alt2HudRecovery::default();

        // Simulate Linux suspend offset: CAN CLOCK_BOOTTIME is 10 hours ahead of CLOCK_MONOTONIC.
        let boot_offset = 36_000_000_000_000u64;
        let mut mono_ns = 10_000_000_000u64;
        for frame in (0..=488).step_by(2) {
            input.now_ns = Some(mono_ns);
            input.can_now_ns = Some(mono_ns + boot_offset);
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
            mono_ns += 20_000_000;
        }
        // Inject a 150 ms real loop stall on consecutive frame numbers (488 -> 490).
        mono_ns += 150_000_000;
        let mut fired_after_stall = Vec::new();
        for frame in (490..=1100).step_by(2) {
            input.now_ns = Some(mono_ns);
            input.can_now_ns = Some(mono_ns + boot_offset);
            if byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame) == 8 {
                fired_after_stall.push(frame);
            }
            mono_ns += 20_000_000;
        }
        // Stall cleared stuck_frames at 490 (dt=0); 500 frames accrue by 990 -> fires at 1022, not 622.
        assert_eq!(fired_after_stall, vec![1022, 1024, 1026]);

        // Now freeze CAN batch timestamps (total CAN stall) while monotonic clock & frames keep running.
        input.main_mode = false;
        input.acc_mode = 0.;
        let frozen_can = mono_ns + boot_offset;
        for frame in (1102..=1300).step_by(2) {
            input.now_ns = Some(mono_ns);
            input.can_now_ns = Some(frozen_can);
            assert_eq!(
                byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame),
                0,
                "frozen CAN batch must block MAIN ON at frame {frame}"
            );
            mono_ns += 20_000_000;
        }

        // Frozen CAN batch must also prevent healthy HDA_MODE2 from resetting attempts.
        fx.adrv1ea.insert("HDA_MODE2".into(), 2.);
        for frame in (1302..=1500).step_by(2) {
            input.now_ns = Some(mono_ns);
            input.can_now_ns = Some(frozen_can);
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
            mono_ns += 20_000_000;
        }
        assert_eq!(recovery.attempts, 1);
    }

    #[test]
    fn stale_1ea_cannot_reset_cap_and_frame_jumps_or_wrap_cannot_bypass_limits() {
        let mut writer = writer();
        let ex = extras();
        let mut fx = Fixture::highway_stuck(2., 2.);
        let mut input = highway_input(&ex);
        let mut recovery = Alt2HudRecovery::default();

        // Forward jump breaks continuous dwell (490 frames + 20-frame gap must restart dwell).
        for frame in (0..=488).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }
        let mut fired_after_jump = Vec::new();
        for frame in (510..=1100).step_by(2) {
            let b = byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame);
            if b == 8 {
                fired_after_jump.push(frame);
            }
        }
        // First tick 510 has dt=0; 500 frames accrue by 1010 -> fires at 1022, NOT 622.
        assert_eq!(fired_after_jump, vec![1022, 1024, 1026]);

        // Exhaust attempts 2 and 3.
        for frame in (1102..=20000).step_by(2) {
            let _ = byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame);
        }
        assert_eq!(recovery.attempts, HUD_RECOVERY_MAX_ATTEMPTS);

        // Stale HDA_MODE2 == 2 must NOT reset attempts.
        fx.adrv1ea.insert("HDA_MODE2".into(), 2.);
        input.hud_1ea_fresh = false;
        for frame in (20002..=20200).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }
        assert_eq!(recovery.attempts, HUD_RECOVERY_MAX_ATTEMPTS);

        // Backward frame wrap must NOT reset attempts.
        fx.adrv1ea.insert("HDA_MODE2".into(), 0.);
        input.hud_1ea_fresh = true;
        for frame in (0..=1000).step_by(2) {
            assert_eq!(byte10(&mut writer, &mut recovery, &mut input, &fx.source(), frame), 0);
        }
        assert_eq!(recovery.attempts, HUD_RECOVERY_MAX_ATTEMPTS);
    }
}
