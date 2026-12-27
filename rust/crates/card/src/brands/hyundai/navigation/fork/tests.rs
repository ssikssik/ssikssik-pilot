use super::*;
use crate::brands::hyundai::{
    bus::CanBus,
    config::CarConfig,
    flags as f,
    parser_inputs::Channel,
    state::{CanSetup, State},
    state_navigation,
};
use capnp::message::Builder;
use openpilot_can::Frame;
use openpilot_params::Params;
use std::path::Path;

type Raw = (u32, &'static str);

// Captured SEGMENT, alternate SEGMENT and two STUBs at the same fork.
const RIGHT: [Raw; 4] = [
    (0x4b9, "ce0779492570fcff"),
    (0x4c1, "ce2739591530fcff"),
    (0x4bf, "ce0719a9a90225e3"),
    (0x4bf, "c6073949a9f915e0"),
];
const LEFT: [Raw; 4] = [
    (0x4b9, "d00779591510fcff"),
    (0x4c1, "d02739492510fcff"),
    (0x4bf, "d00719a9a9f915e0"),
    (0x4bf, "d0073949a90225e1"),
];
const HEARTBEAT: [Raw; 2] = [(0x4a3, "41649a0940000100"), (0x4b4, "03000d4050750420")];
const PADDING: Raw = (0x4b9, "ffffffffffffffff");

fn frame((address, data): Raw) -> Frame {
    let data = (0..data.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&data[i..i + 2], 16).unwrap())
        .collect();
    Frame {
        address,
        data,
        bus: 0,
    }
}

struct Rig {
    state: State,
    _dir: tempfile::TempDir,
    live: bool,
    valid: bool,
    gear: GearShifter,
    v_ego: f32,
}

impl Rig {
    fn new(candidate: &str, mode: &str) -> Self {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put("VehicleNaviRouteDrive", b"1").unwrap();
        params
            .put("VehicleNaviCanControl", mode.as_bytes())
            .unwrap();
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let config = CarConfig {
            candidate: candidate.into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.9,
            steer_ratio: 14.,
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            kick: false,
            kick_no_lever: false,
            kick_alt_stalk: false,
            kick_no_stock: false,
            classic_cgw: false,
        };
        let setup = CanSetup {
            path: &path,
            fingerprints: &[],
            now_ns: 0,
        };
        let mut state = State::new(config, params, setup).unwrap();
        if !state.navigation.wrapped && !state.navigation.ev4 {
            for (key, name) in [
                ("hda_info_4a3", "HDA_INFO_4A3"),
                ("navi_position_4b4", "NEW_MSG_4B4"),
                ("navi_segment_4b9", "NEW_MSG_4B9"),
                ("navi_profile_4be", "NEW_MSG_4BE"),
                ("navi_stub", "NEW_MSG_4BF"),
            ] {
                state.inputs.captures.insert(key, (Channel::Pt, name));
            }
        }
        Self {
            state,
            _dir: dir,
            live: true,
            valid: true,
            gear: GearShifter::Drive,
            v_ego: 16.,
        }
    }

    fn batches(&mut self, batches: &[(u64, Vec<Raw>)], distance: f64) -> (u8, f32, i8, f32) {
        let packets: Vec<_> = batches
            .iter()
            .enumerate()
            .map(|(i, (ms, frames))| Packet {
                mono_time: ms * 1_000_000,
                frames: HEARTBEAT
                    .into_iter()
                    .filter(|_| i == 0 && self.live)
                    .chain(frames.iter().copied())
                    .map(frame)
                    .collect(),
            })
            .collect();
        self.state.inputs.update(&packets).unwrap();
        self.state.navigation.total_distance = distance;
        let mut message = Builder::new_default();
        let mut ret = message.init_root::<car_state::Builder<'_>>();
        ret.set_can_valid(self.valid);
        ret.set_gear_shifter(self.gear);
        ret.set_v_ego(self.v_ego);
        state_navigation::update(&mut self.state, ret.reborrow(), false, true, false).unwrap();
        // The guided fork is not a turn: only CAN validity and the final turn admit it.
        self.state.update_fork(&packets, ret.reborrow()).unwrap();
        let out = ret.into_reader();
        if out.get_vehicle_navi_adasis_fork_side() != 0 {
            assert_eq!(out.get_vehicle_navi_turn_source(), 2);
            assert_eq!(out.get_vehicle_navi_turn_info(), -1);
        }
        (
            out.get_vehicle_navi_adasis_fork_side(),
            out.get_vehicle_navi_adasis_fork_distance(),
            out.get_vehicle_navi_turn_info(),
            out.get_speed_bump_distance(),
        )
    }

    fn step(&mut self, ms: u64, frames: &[Raw]) -> u8 {
        self.batches(&[(ms, frames.to_vec())], 0.).0
    }

    /// The route is selected, then the whole fork is described and confirmed.
    fn armed(candidate: &str, frames: &[Raw]) -> Self {
        let mut rig = Self::new(candidate, "1");
        assert_eq!(rig.step(1000, &frames[..1]), 0);
        assert_eq!(rig.step(1100, frames), 0);
        assert_eq!(rig.step(1600, &[PADDING]), 0);
        rig
    }
}

#[test]
fn selected_fork_burst() {
    for (frames, side, target) in [(RIGHT, 2, 1998.), (LEFT, 1, 2000.)] {
        let mut rig = Rig::armed("KIA_K8_HEV_PE", &frames);
        let out = rig.batches(&[(2200, vec![])], 18.);
        assert_eq!((out.0, out.1), (side, target - 18.));
        rig.state
            .settings
            .put("VehicleNaviRouteDrive", b"0")
            .unwrap();
        rig.state.navigation.params_counter = 99;
        assert_eq!(rig.step(2300, &[]), 0);
        assert!(rig.state.fork.is_none());
    }
}

#[test]
fn missing_short_or_inconsistent_alternate() {
    for other in [
        None,
        Some((0x4c1, "ce2739591530fc")),
        Some((0x4c1, "ce2779591530fcff")),
        Some((0x4c1, "ce2739592530fcff")),
        Some((0x4c1, "002039591530fcff")),
    ] {
        let mut frames = RIGHT.to_vec();
        frames.remove(1);
        if let Some(other) = other {
            frames.insert(1, other);
        }
        let mut rig = Rig::armed("KIA_K8_HEV_PE", &frames);
        assert_eq!(rig.step(2200, &[]), 0);
    }
}

#[test]
fn fork_cannot_survive_invalid_input() {
    for reason in 0..5 {
        let mut rig = Rig::armed("KIA_K8_HEV_PE", &RIGHT);
        assert_eq!(rig.step(2200, &[]), 2);
        let cancel = (0x4b9, "0000b85925000000");
        let (ms, frames) = match reason {
            0 => (2400, vec![cancel]),
            1 => (2400, [&[cancel][..], &RIGHT].concat()),
            2 => (3300, vec![]),
            _ => (2400, vec![]),
        };
        rig.live = reason != 2;
        rig.valid = reason != 3;
        if reason == 4 {
            rig.gear = GearShifter::Reverse;
        }
        assert_eq!(rig.step(ms, &frames), 0, "{reason}");
        (rig.live, rig.valid, rig.gear) = (true, true, GearShifter::Drive);
        assert_eq!(rig.step(3400, &RIGHT[..1]), 0, "{reason}");
        assert_eq!(rig.step(4100, &[]), 0, "{reason}");
    }
}

#[test]
fn same_messages_use_the_same_pairing_and_wrapped_cars_keep_their_own() {
    for car in ["KIA_K8_HEV_1ST_GEN", "HYUNDAI_IONIQ_5", "GENESIS_GV80_PE"] {
        let mut rig = Rig::armed(car, &RIGHT);
        assert_eq!(rig.step(2200, &[]), 2, "{car}");
    }
    for car in ["KIA_EV4", "KIA_PV5"] {
        let mut rig = Rig::new(car, "1");
        rig.live = false;
        assert_eq!(rig.step(1000, &[]), 0);
        assert!(rig.state.fork.is_none(), "{car}");
    }
}

#[test]
fn branch_cancel_then_new_route_forgets_the_old_fork() {
    for same_batch in [false, true] {
        let mut rig = Rig::armed("KIA_K8_HEV_PE", &RIGHT);
        assert_eq!(rig.step(2200, &[]), 2);
        // The chosen branch loses its guidance bit, then a new route starts on the same path.
        let cancel = (0x4bf, "ce0719a9a10225e3");
        if same_batch {
            let out = rig.batches(&[(2300, vec![cancel]), (2310, vec![RIGHT[0]])], 0.);
            assert_eq!(out.0, 0);
        } else {
            assert_eq!(rig.step(2300, &[cancel]), 0);
            assert_eq!(rig.step(2310, &RIGHT[..1]), 0);
        }
        assert_ne!(rig.state.fork.as_ref().unwrap().route_time, 0);
        assert_eq!(rig.step(3000, &[]), 0);
        // The new route describes its own fork again.
        rig.step(3100, &RIGHT);
        rig.step(3700, &[]);
        assert_eq!(rig.step(4200, &[]), 2);
    }
}

fn add(matcher: &mut SelectedFork, stamp: u64, target: f64, a: f64, b: f64) {
    for (selected, angle) in [
        (true, None),
        (false, None),
        (true, Some(a)),
        (false, Some(b)),
    ] {
        matcher.add(Branch {
            stamp,
            target,
            selected,
            form: 5,
            lanes: 1,
            angle,
        });
    }
}

#[test]
fn matcher_expiry_contradiction_and_nearby_forks() {
    let mut matcher = SelectedFork::default();
    add(&mut matcher, SECOND, 500., -10., 5.);
    add(&mut matcher, SECOND, 503., -10., 5.);
    assert_eq!(matcher.guidance(2 * SECOND, 10.), Some((1, 490.)));
    assert_eq!(matcher.guidance(122 * SECOND, 10.), None);
    assert_eq!(matcher.guidance(2 * SECOND, 501.), None);
    add(&mut matcher, SECOND, 500., 5., -10.);
    add(&mut matcher, SECOND, 500., -10., 5.);
    assert_eq!(matcher.guidance(2 * SECOND, 10.), None);
    matcher.clear();
    add(&mut matcher, SECOND, 500., -10., 5.);
    add(&mut matcher, SECOND, 550., -10., 5.);
    assert_eq!(matcher.guidance(2 * SECOND, 10.), None);
    for angle in [0., -5., 45.] {
        matcher.clear();
        add(&mut matcher, SECOND, 500., -10., angle);
        assert_eq!(matcher.guidance(2 * SECOND, 10.), None);
    }
    // Stale parts do not join.
    matcher.clear();
    for (stamp, angles) in [(SECOND, [None, None]), (10 * SECOND, [Some(-5.), Some(5.)])] {
        for (selected, angle) in [true, false].into_iter().zip(angles) {
            matcher.add(Branch {
                stamp,
                target: 500.,
                selected,
                form: 5,
                lanes: 1,
                angle,
            });
        }
    }
    assert_eq!(matcher.guidance(12 * SECOND, 30.), None);
}

#[test]
fn bump_route_before_padding_is_used_without_renewing_it() {
    const SEGMENT: Raw = (0x4b9, "ca0779034470fcff");
    const BUMP: Raw = (0x4be, "060000000fe0081c");
    for (mode, distance) in [("2", 15.), ("3", 0.)] {
        let mut rig = Rig::new("KIA_K8_HEV_PE", mode);
        rig.live = false;
        let batch = [
            (1000, vec![SEGMENT]),
            (1010, vec![PADDING, BUMP]),
            (1020, vec![PADDING]),
        ];
        assert_eq!(rig.batches(&batch, 0.).3, distance, "mode {mode}");
        if mode != "2" {
            continue;
        }
        assert_eq!(rig.state.navigation.segment_timestamp, 1_000_000_000);
        assert_eq!(rig.state.navigation.route_path, Some(8));
        assert_eq!(rig.state.navigation.curve.path_index, None);
        // Padding never extends the two seconds of the real frame.
        assert_eq!(rig.batches(&[(3000, vec![PADDING])], 0.).3, 15.);
        assert_eq!(rig.batches(&[(3001, vec![PADDING])], 0.).3, 0.);
        assert_eq!(rig.state.navigation.route_path, None);
    }
}

#[test]
fn switching_to_the_route_mode_keeps_the_route_of_that_update() {
    let mut rig = Rig::new("KIA_K8_HEV_PE", "1");
    rig.live = false;
    rig.batches(&[(900, vec![PADDING])], 0.);
    rig.state.settings.put("VehicleNaviCanControl", b"2").unwrap();
    rig.state.navigation.params_counter = 99;
    let batch = [
        (1000, vec![(0x4b9, "ca0779034470fcff")]),
        (1010, vec![PADDING]),
    ];
    rig.batches(&batch, 0.);
    assert_eq!(rig.state.navigation.mode, 2);
    assert_eq!(rig.state.navigation.route_path, Some(8));
}

#[test]
fn padding_cannot_hide_a_newer_route_change() {
    // Same path, then a frame of path 9 before the padding.
    let mut rig = Rig::new("KIA_K8_HEV_PE", "2");
    let batch = [
        (1000, vec![(0x4b9, "ca0779034470fcff")]),
        (1010, vec![(0x4b9, "0020410600000000")]),
        (1020, vec![PADDING, (0x4be, "060000000fe0081c")]),
    ];
    assert_eq!(rig.batches(&batch, 0.).3, 0.);
    assert_eq!(rig.state.navigation.segment_timestamp, 1_010_000_000);
    assert_eq!(rig.state.navigation.route_path, Some(9));
}
