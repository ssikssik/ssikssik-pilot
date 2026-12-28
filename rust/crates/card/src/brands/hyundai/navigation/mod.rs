pub mod curve;
pub(super) mod ev4;
mod events;
pub(super) mod fork;
mod fork_shadow;
mod gv80;
mod limits;
pub mod policy;
mod profile;
mod pv5;
pub mod section_average;
pub mod speedcam;
use super::{parameters::setting_int, wire::Values, Error};
use openpilot_params::Params;
pub use profile::{EventType, Profile};
use std::collections::VecDeque;

#[derive(Default)]
pub(in crate::brands::hyundai) struct NonEv4Navi {
    pub(in crate::brands::hyundai) motorway_frames: u16,
    pub(in crate::brands::hyundai) previous_sign: u8,
    pub(in crate::brands::hyundai) roundabout_frames: u16,
    pub(in crate::brands::hyundai) tunnel_notice: u16,
    pub(in crate::brands::hyundai) tunnel_banned: bool,
    pub(in crate::brands::hyundai) roundabout_hold: bool,
    pub(in crate::brands::hyundai) tunnel_hold: bool,
    pub(in crate::brands::hyundai) turn: ev4::Turn,
}

#[derive(Clone, Debug)]
pub struct Event {
    pub id: u64,
    pub kind: EventType,
    pub speed: f64,
    pub subtype: u8,
    pub target: f64,
    pub cancelled: bool,
    pub deferred_path: Option<u8>,
}

#[derive(Clone, Copy, Debug)]
pub struct Gv80TbtTurn {
    pub target: f64,
    pub turn_type: i8,
    pub angle: f64,
    pub min_offset: f64,
    pub invalid: bool,
}

/// Exit or on-ramp confirmed by a selected-path / untaken-branch `0x4B5` pair.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Gv80Fork {
    target: f64,
    /// 3 = left, 4 = right.
    fork_type: i8,
    min_offset: f64,
    /// Queued on a city road: ends once the car is on the freeway.
    city_onramp: bool,
}

/// A recent `0x4B5` sub-path 0 (selected path) frame.
#[derive(Clone, Copy, Debug)]
struct Gv80MainStub {
    ts: u64,
    path: u8,
    offset: f64,
    target: f64,
    angle: f64,
    ramp: bool,
    city: bool,
}

#[derive(Clone, Debug)]
pub struct Ev4Section {
    pub start: f64,
    pub end: f64,
    pub speed: f64,
    pub entered: bool,
    pub end_snapped: bool,
    pub start_cam_seen: bool,
    pub hda_seen_before_start: bool,
}

#[derive(Default, Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Output {
    pub speed_limit: f64,
    pub speed_limit_distance: f64,
    pub bump_distance: f64,
    pub school_zone: bool,
    pub active: bool,
    pub section_active: bool,
    pub available: bool,
    pub speed: f64,
    pub curve: curve::CurveOutput,
}

#[derive(Default)]
pub struct Input<'a> {
    pub hda: Option<&'a Values>,
    pub position: Option<&'a Values>,
    pub segment: Option<&'a Values>,
    /// PV5 0x099, used only for the curve route state.
    pub curve_segment: Option<&'a Values>,
    pub profile: Option<&'a Values>,
    /// GV80 legacy head unit PROLONG profile on 0x4B8 (carrot a76e989f).
    pub profile_4b8: Option<&'a Values>,
    /// Alternate 0x4B5 segment message (GV80 / alt legacy navi family).
    pub segment_4b5: Option<&'a Values>,
    /// Alternate 0x4DE position message (GV80 / alt legacy navi family).
    pub position_4de: Option<&'a Values>,
    pub status: Option<&'a Values>,
    pub proshort: Option<&'a Values>,
    pub proshort_4b7: Option<&'a Values>,
    pub ramp: Option<&'a Values>,
    pub ramp_4b0: Option<&'a Values>,
    pub stub: Option<&'a Values>,
    pub profile_timestamp: u64,
    pub profile_4b8_timestamp: u64,
    pub position_timestamp: u64,
    pub segment_timestamp: u64,
    pub segment_4b5_timestamp: u64,
    pub position_4de_timestamp: u64,
    pub hda_timestamp: u64,
    pub status_timestamp: u64,
    pub proshort_timestamp: u64,
    pub proshort_4b7_timestamp: u64,
    pub ramp_timestamp: u64,
    pub ramp_4b0_timestamp: u64,
    pub stub_timestamp: u64,
    pub position_4b4_raw: Option<[u8; 8]>,
    pub segment_4b5_raw: Option<[u8; 8]>,
    /// Every segment frame of this update, for a route hidden behind trailing padding.
    pub segment_batch: &'a [(u64, [u8; 8])],
    pub segment_4b5_batch: &'a [(u64, [u8; 8])],
    pub stub_batch: &'a [(u64, Option<curve::DecodedJunction>)],
    pub profile_slot1_raw: Option<[u8; 8]>,
    pub status_raw: Option<[u8; 24]>,
    /// Explicit 0x2A3 TBT `(turn_info, turn_distance, turn_distance_unconfirmed)`, if active.
    pub turn_state: Option<(i8, f64, bool)>,
    pub segment_4b5_size: usize,
    pub position_4de_size: usize,
    pub proshort_4b7_size: usize,
    pub ramp_4b0_size: usize,
    pub v_ego: f64,
    pub steering_angle_deg: f64,
    pub last_update: u64,
    pub pt_timeout: bool,
    pub alt_timeout: bool,
    pub hda_size: usize,
    pub status_size: usize,
    pub metric: bool,
}

pub struct Navigation {
    pub camera_policy: speedcam::SpeedcamPolicy,
    /// KIA_PV5: wrapped 0x364/0x093 with the 0x380 section status.
    pub wrapped: bool,
    /// KIA_EV4 (carrot 693efb885/e48fff204): wrapped 0x364/0x099/0x093;
    /// position is carried on 0x363.
    pub ev4: bool,
    /// GENESIS_GV80 stock navigation match (`0x4A3` TollExist, `0x4B8` kind=8, tunnel fallback).
    pub gv80_navi: bool,
    pub segment_4b9_seen: bool,
    pub position_4de_seen: bool,
    pub segment_4b5_seen: bool,
    pub segment_4b5_active: bool,
    pub segment_4b5_timestamp: u64,
    pub gv80_horizon_timestamp: u64,
    pub gv80_road_horizon: Vec<(f64, u8)>,
    pub gv80_bump_history: Vec<f64>,
    gv80_steer_history: VecDeque<f64>,
    gv80_yaw_deltas: VecDeque<f64>,
    gv80_steer_ratio: f64,
    gv80_wheelbase: f64,
    pub gv80_tollgate_target: Option<f64>,
    pub gv80_toll_cooldown_until: Option<f64>,
    pub gv80_tbt_turns: Vec<Gv80TbtTurn>,
    gv80_forks: Vec<Gv80Fork>,
    gv80_main_stubs: VecDeque<Gv80MainStub>,
    pub gv80_lane_horizon: Vec<(f64, u8)>,
    pub segment_road_horizon: Vec<(f64, u8)>,
    pub ev4_deferred_bumps: Vec<(u8, f64, u64)>,
    pub ev4_navi_status: Option<(u8, u8)>,
    pub ev4_section: Option<Ev4Section>,
    pub ev4_next_section: Option<Ev4Section>,
    pub ev4_section_mismatch_nanos: Option<u64>,
    pub ev4_section_proshort_timestamp: u64,
    pub ev4_map_cam_active: bool,
    pub ev4_map_cam_speed: f64,
    pub total_distance: f64,
    pub speed_limit_distance: f64,
    pub distance_time: f64,
    pub mode: i32,
    pub school_control: bool,
    pub params_counter: u32,
    pub events: Vec<Event>,
    pub segment_timestamp: u64,
    pub profile_timestamp: u64,
    pub profile_4b8_timestamp: u64,
    pub available: bool,
    pub route_reset_timestamp: u64,
    pub route_state: u8,
    pub route_path: Option<u8>,
    pub road_class: u8,
    pub camera_target: Option<f64>,
    pub camera_event: Option<Event>,
    pub camera_speed: f64,
    pub camera_status_target: Option<f64>,
    pub speed_zone_active: bool,
    pub speed_zone_speed: f64,
    pub speed_zone_uses_position: bool,
    pub speed_zone_uses_navi_status: bool,
    pub speed_zone_lost_nanos: Option<u64>,
    pub section_merge_ignored: bool,
    pub section_route_exit: bool,
    pub prev_range_section_active: bool,
    pub school_active: bool,
    pub school_start_distance: f64,
    pub school_uses_status: bool,
    pub school_uses_navi_status: bool,
    pub school_lost_nanos: Option<u64>,
    pub prev_link_class: Option<u8>,
    pub merge_pending: bool,
    pub merge_distance: f64,
    pub merge_nanos: u64,
    pub cam_warn_active: bool,
    pub cam_warn_speed: f64,
    pub cam_warn_start_dist: f64,
    pub cam_warn_start_nanos: u64,
    pub last_cam_pass_dist: Option<f64>,
    pub last_cam_pass_speed: f64,
    pub last_cam_pass_nanos: u64,
    pub pv5_section_previous: bool,
    pub pv5_completed_speed: f64,
    pub curve: curve::CurveState,
    pub(super) fork_shadow: Option<fork_shadow::ForkShadow>,
    pub(super) ev4_guidance: ev4::Guidance,
    pub(in crate::brands::hyundai) non_ev4: NonEv4Navi,
    next_event: u64,
}

impl Navigation {
    pub fn new(config: &super::config::CarConfig, settings: &Params) -> Result<Self, Error> {
        let candidate = config.candidate.as_str();
        let mut nav = Self::with(
            candidate == "KIA_PV5",
            openpilot_drive_profiles::drive_profile(candidate).hyundai_wrapped_nav,
            f64::from(setting_int(settings, "VehicleSpeedCameraDistanceTime")?.clamp(10, 200))
                / 10.,
            setting_int(settings, "VehicleNaviCanControl")?.clamp(0, 3),
            settings.get_bool("VehicleNaviSchoolZoneControl")?,
        );
        if nav.ev4 && settings.get_bool("VehicleNaviForkShadow")? {
            nav.fork_shadow = Some(Default::default());
        }
        nav.gv80_navi = candidate == "GENESIS_GV80";
        nav.gv80_steer_ratio = config.steer_ratio.max(8.);
        nav.gv80_wheelbase = config.wheelbase.max(2.);
        let roundabout = settings.get_bool("RoundaboutLaneChangeHold")?;
        let tunnel = settings.get_bool("TunnelLaneChangeHold")?;
        nav.ev4_guidance.roundabout_hold = roundabout;
        nav.ev4_guidance.tunnel_hold = tunnel;
        nav.non_ev4.roundabout_hold = roundabout;
        nav.non_ev4.tunnel_hold = tunnel;
        nav.curve.config = curve::CurveConfig::read(settings)?;
        Ok(nav)
    }

    pub(super) fn with(
        wrapped: bool,
        ev4: bool,
        distance_time: f64,
        mode: i32,
        school_control: bool,
    ) -> Self {
        Self {
            camera_policy: speedcam::SpeedcamPolicy::default(),
            wrapped,
            ev4,
            gv80_navi: false,
            segment_4b9_seen: false,
            position_4de_seen: false,
            segment_4b5_seen: false,
            segment_4b5_active: false,
            segment_4b5_timestamp: 0,
            gv80_horizon_timestamp: 0,
            gv80_road_horizon: Vec::new(),
            gv80_bump_history: Vec::new(),
            gv80_steer_history: VecDeque::with_capacity(gv80::GV80_RESET_STEER_WINDOW_FRAMES),
            gv80_yaw_deltas: VecDeque::new(),
            gv80_steer_ratio: 15.,
            gv80_wheelbase: 2.95,
            gv80_tollgate_target: None,
            gv80_toll_cooldown_until: None,
            gv80_tbt_turns: Vec::new(),
            gv80_forks: Vec::new(),
            gv80_main_stubs: VecDeque::new(),
            gv80_lane_horizon: Vec::new(),
            segment_road_horizon: Vec::new(),
            ev4_deferred_bumps: Vec::new(),
            ev4_navi_status: None,
            ev4_section: None,
            ev4_next_section: None,
            ev4_section_mismatch_nanos: None,
            ev4_section_proshort_timestamp: 0,
            ev4_map_cam_active: false,
            ev4_map_cam_speed: 0.,
            total_distance: 0.,
            speed_limit_distance: 0.,
            distance_time,
            mode,
            school_control,
            params_counter: 0,
            events: Vec::with_capacity(32),
            segment_timestamp: 0,
            profile_timestamp: 0,
            profile_4b8_timestamp: 0,
            available: false,
            route_reset_timestamp: 0,
            route_state: 0,
            route_path: None,
            road_class: 7,
            camera_target: None,
            camera_event: None,
            camera_speed: 0.,
            camera_status_target: None,
            speed_zone_active: false,
            speed_zone_speed: 0.,
            speed_zone_uses_position: false,
            speed_zone_uses_navi_status: false,
            speed_zone_lost_nanos: None,
            section_merge_ignored: false,
            section_route_exit: false,
            prev_range_section_active: false,
            school_active: false,
            school_start_distance: 0.,
            school_uses_status: false,
            school_uses_navi_status: false,
            school_lost_nanos: None,
            prev_link_class: None,
            merge_pending: false,
            merge_distance: 0.,
            merge_nanos: 0,
            cam_warn_active: false,
            cam_warn_speed: 0.,
            cam_warn_start_dist: 0.,
            cam_warn_start_nanos: 0,
            last_cam_pass_dist: None,
            last_cam_pass_speed: 0.,
            last_cam_pass_nanos: 0,
            pv5_section_previous: false,
            pv5_completed_speed: 0.,
            curve: curve::CurveState::default(),
            fork_shadow: None,
            ev4_guidance: Default::default(),
            non_ev4: Default::default(),
            next_event: 0,
        }
    }

    pub fn controlled_access(&self, input: &Input<'_>) -> bool {
        let link = input
            .hda
            .and_then(|data| data.get("LinkClass"))
            .copied()
            .unwrap_or(0.);
        [1., 2., 3.].contains(&link) || [1, 2].contains(&self.current_segment_road_class())
    }

    pub fn clear_events(&mut self) {
        self.clear_events_with(false);
    }
    pub fn clear_events_with(&mut self, keep_entered_section: bool) {
        self.camera_policy.clear();
        self.events.clear();
        self.ev4_deferred_bumps.clear();
        self.camera_target = None;
        self.camera_event = None;
        if !(keep_entered_section && self.ev4_section.as_ref().is_some_and(|sec| sec.entered)) {
            self.ev4_section = None;
            self.ev4_section_mismatch_nanos = None;
        }
        self.ev4_next_section = None;
        self.gv80_tbt_turns.clear();
        self.gv80_forks.clear();
        self.gv80_main_stubs.clear();
        self.gv80_tollgate_target = None;
    }
    pub fn clear_school(&mut self) {
        self.school_active = false;
        self.school_start_distance = self.total_distance;
        self.school_uses_status = false;
        self.school_uses_navi_status = false;
        self.school_lost_nanos = None;
    }
    pub fn clear_speed_zone(&mut self) {
        self.speed_zone_active = false;
        self.speed_zone_speed = 0.;
        self.speed_zone_uses_position = false;
        self.speed_zone_uses_navi_status = false;
        self.speed_zone_lost_nanos = None;
        self.section_merge_ignored = false;
    }
    pub fn clear_route_filtered(&mut self) {
        if self.mode < 2 {
            return;
        }
        self.events.retain(|event| match event.kind {
            EventType::Camera => self.mode == 2,
            EventType::Bump => false,
            EventType::SpeedZone | EventType::SchoolZone => true,
        });
        if self
            .camera_event
            .as_ref()
            .is_some_and(|cached| !self.events.iter().any(|event| event.id == cached.id))
        {
            self.camera_event = None;
            self.camera_target = None;
        }
        if self.mode == 3 {
            self.clear_speed_zone();
        }
    }

    pub fn refresh(&mut self, settings: &Params) -> Result<bool, Error> {
        self.params_counter += 1;
        if self.params_counter < 100 {
            return Ok(false);
        }
        self.params_counter = 0;
        let distance_time =
            f64::from(setting_int(settings, "VehicleSpeedCameraDistanceTime")?.clamp(10, 200))
                / 10.;
        let changed = distance_time != self.distance_time;
        self.distance_time = distance_time;
        if changed && self.camera_status_target.is_some() {
            self.camera_status_target =
                Some(self.total_distance + self.camera_speed * distance_time);
        }
        let mode = setting_int(settings, "VehicleNaviCanControl")?.clamp(0, 3);
        if mode != self.mode {
            self.mode = mode;
            self.ev4_deferred_bumps.clear();
            if mode == 0 {
                self.clear_events();
                self.clear_speed_zone();
            } else if mode >= 2 {
                self.clear_route_filtered();
            }
        }
        let school = settings.get_bool("VehicleNaviSchoolZoneControl")?;
        if school != self.school_control {
            self.school_control = school;
            if !school {
                self.clear_school();
            }
        }
        self.curve.config = curve::CurveConfig::read(settings)?;
        Ok(changed)
    }
}

#[cfg(test)]
mod ev4_tests {
    use super::{Input, Navigation, Output, Values};

    fn input<'a>(segment: Option<&'a Values>, segment_ts: u64, hda_ts: u64) -> Input<'a> {
        Input {
            segment,
            segment_timestamp: segment_ts,
            hda_timestamp: hda_ts,
            last_update: segment_ts.max(hda_ts),
            metric: true,
            ..Input::default()
        }
    }

    fn segment(bytes: [u8; 8]) -> Values {
        (1..=8)
            .map(|i| (format!("BYTE_{i}").into(), f64::from(bytes[i - 1])))
            .collect()
    }

    #[test]
    fn ev4_stock_navigation_is_available_from_its_hda_info() {
        for (ev4, expected) in [(true, true), (false, false)] {
            let mut navigation = Navigation::with(false, ev4, 3., 1, false);
            let mut output = Output::default();
            navigation
                .update_events(&input(None, 0, 1_000), &mut output, false)
                .expect("update");
            assert_eq!(output.available, expected, "ev4 {ev4}");
        }
    }

    #[test]
    fn padding_does_not_renew_the_route() {
        // BYTE_3 bit 6 is route state 1 (on route). Both EV4 wrapped and legacy 8B
        // all-FF segments are padding and must not renew the existing route timeout.
        let route = segment([0, 0, 0x40, 0, 0, 0, 0, 0]);
        let padding = segment([0xff; 8]);
        for ev4 in [true, false] {
            let mut navigation = Navigation::with(false, ev4, 3., 1, false);
            navigation
                .update_route(&input(Some(&route), 100, 0))
                .expect("route");
            assert_eq!(navigation.route_state, 1);
            navigation
                .update_route(&input(Some(&padding), 200, 0))
                .expect("padding");
            assert_eq!(navigation.segment_timestamp, 100, "ev4 {ev4}");
        }
    }

    #[test]
    fn curve_route_reset_does_not_touch_camera_route_reset() {
        // route 1 with path index 0 and route 3 reset the curve input only; the
        // camera/bump filter keeps resetting on recalculation (route 2) alone.
        let path0 = segment([0, 0, 0x40, 0, 0, 0, 0, 0]);
        let invalid = segment([0, 0, 0xC0, 0, 0, 0, 0, 0]);
        let recalc = segment([0, 0, 0x80, 0, 0, 0, 0, 0]);
        let mut navigation = Navigation::with(false, false, 3., 1, false);
        navigation
            .update_route(&input(Some(&path0), 100, 0))
            .expect("path0");
        navigation
            .update_route(&input(Some(&invalid), 200, 0))
            .expect("invalid");
        assert_eq!(navigation.route_reset_timestamp, 0);
        assert_eq!(navigation.curve.route_reset_timestamp, 200);
        navigation
            .update_route(&input(Some(&recalc), 300, 0))
            .expect("recalc");
        assert_eq!(navigation.route_reset_timestamp, 300);
    }

    fn camera_profile(offset: f64) -> Values {
        // PROLONG type 16, value (speed code 13 → 60 km/h) << 4 | kind 1, offset ahead.
        [
            ("PROLONG_VALUE", f64::from((13u32 << 4) | 1)),
            ("PROLONG_OFFSET", offset),
            ("PROLONG_PATH_INDEX", 0.),
            ("PROLONG_PROFILE_TYPE", 16.),
        ]
        .into_iter()
        .map(|(k, v)| (k.into(), v))
        .collect()
    }

    #[test]
    fn legacy_4b8_profile_feeds_the_same_events_as_4be() {
        // carrot a76e989f: GV80 sends PROLONG on 0x4B8; PV5/EV4 ignore it.
        let profile = camera_profile(400.);
        for (wrapped, ev4, expected) in [(false, false, 1), (false, true, 0), (true, false, 0)] {
            let mut navigation = Navigation::with(wrapped, ev4, 3., 1, false);
            let mut gv80 = input(None, 0, 0);
            gv80.profile_4b8 = Some(&profile);
            gv80.profile_4b8_timestamp = 500;
            let mut output = Output::default();
            navigation
                .update_events(&gv80, &mut output, false)
                .expect("update");
            assert_eq!(
                navigation.events.len(),
                expected,
                "wrapped {wrapped} ev4 {ev4}"
            );
            assert!(output.available || wrapped || ev4);
        }
    }

    #[test]
    fn pv5_segment_feeds_only_the_curve_route() {
        // route 1, path 8
        let route = segment([0, 0, 0x41, 0, 0, 0, 0, 0]);
        let mut navigation = Navigation::with(true, false, 3., 2, false);
        let mut pv5 = input(None, 100, 0);
        pv5.curve_segment = Some(&route);
        navigation.update_route(&pv5).expect("pv5");
        assert_eq!(navigation.curve.route_state, 1);
        assert_eq!(navigation.curve.path_index, Some(8));
        assert_eq!(navigation.route_path, None);
        assert_eq!(navigation.segment_timestamp, 0);
    }
}
