//! EV4 receive-side observations and stock navigation. Distances are in metres.
use super::super::{
    parser_inputs::{Channel, Inputs},
    wire::{get, Values},
    Error,
};
use super::Input;
use openpilot_cereal::car_capnp::car_state;
mod junction;
mod turn;
pub(super) use turn::Turn;

#[derive(Default)]
pub(in crate::brands::hyundai) struct Guidance {
    road_horizon: Vec<(f64, u8)>,
    previous_sign: u8,
    roundabout_frames: u16,
    tunnel_notice: u16,
    tunnel_banned: bool,
    motorway_frames: u16,
    pub(in crate::brands::hyundai) roundabout_hold: bool,
    pub(in crate::brands::hyundai) tunnel_hold: bool,
    turn: turn::Turn,
    junctions: junction::Junctions,
}

impl Guidance {
    // ADASIS broadcasts upcoming road classes before the vehicle reaches them.
    pub(super) fn road_segment(
        &mut self,
        traveled: f64,
        segment: &super::profile::Segment,
        path_changed: bool,
    ) {
        if path_changed || segment.route == 2 {
            self.road_horizon.clear();
        }
        if segment.road == 7 {
            return;
        }
        if segment.route == 2 {
            self.road_horizon.push((traveled, segment.road));
            return;
        }
        if segment.offset == 8191 {
            return;
        }
        self.road_class(traveled);
        let start = traveled + f64::from(segment.offset);
        self.road_horizon
            .retain(|&(d, _)| (d - start).abs() >= 15. || d <= traveled && d < start);
        self.road_horizon.push((start, segment.road));
        self.road_horizon.sort_by(|a, b| a.0.total_cmp(&b.0));
        self.road_horizon.truncate(32);
    }

    pub(in crate::brands::hyundai) fn road_class(&mut self, traveled: f64) -> Option<u8> {
        let behind = self
            .road_horizon
            .partition_point(|&(start, _)| start <= traveled);
        if behind == 0 {
            return None;
        }
        if behind > 1 {
            self.road_horizon.drain(..behind - 1);
        }
        Some(self.road_horizon[0].1)
    }

    /// Decode explicit 24-byte `0x2A3` TBT before `update_events` so EV4 deferred bumps
    /// and early-exit section checks see the current tick's explicit TBT (`carstate.py:3535`).
    pub(in crate::brands::hyundai) fn update_tbt(
        &mut self,
        inputs: &Inputs,
        nav: &Input<'_>,
        odometer: f64,
        out: car_state::Builder<'_>,
    ) -> Result<bool, Error> {
        let now = nav.last_update;
        let hda = nav.hda.filter(|_| {
            nav.hda_timestamp > 0
                && now
                    .checked_sub(nav.hda_timestamp)
                    .is_some_and(|v| v <= 2_000_000_000)
        });
        let link = hda
            .map(|v| get(v, "LinkClass"))
            .transpose()?
            .map(|v| v as u8);
        self.turn.update_tbt(inputs, link, odometer, out)
    }

    #[allow(clippy::too_many_arguments)]
    pub(in crate::brands::hyundai) fn update_post_events(
        &mut self,
        inputs: &Inputs,
        nav: &Input<'_>,
        odometer: f64,
        controlled_segment: bool,
        route_reset: u64,
        tbt_pending: bool,
        mut out: car_state::Builder<'_>,
    ) -> Result<(), Error> {
        let now = nav.last_update;
        let latest = inputs.pt.last_update.max(inputs.cam.last_update).max(now);
        if inputs.message_fresh(Channel::Cam, "ADRV_0x1ea", 32, latest, 150_000_000) {
            let packed = inputs.cam.signal("ADRV_0x1ea", "SET_ME_FF")? as u8;
            let (lane, count) = (packed >> 4, packed & 15);
            if lane > 0 && lane <= count && count < 15 {
                out.set_vehicle_navi_current_lane(lane);
                out.set_vehicle_navi_lane_count(count);
            }
        }
        out.set_vehicle_navi_mapped_lane_count(mainline_lane_count(inputs, latest)?);
        if let Some(power) = drive_power(inputs, latest)? {
            out.set_ev_drive_power_estimate_valid(true);
            out.set_ev_drive_power_estimate_kw(power as f32);
        }
        let hda = nav.hda.filter(|_| {
            nav.hda_timestamp > 0
                && now
                    .checked_sub(nav.hda_timestamp)
                    .is_some_and(|v| v <= 2_000_000_000)
        });
        let hda_fresh = hda.is_some();
        let link = hda
            .map(|v| get(v, "LinkClass"))
            .transpose()?
            .unwrap_or_default() as u8;
        let fork = hda
            .map(|v| get(v, "Frwinfo"))
            .transpose()?
            .unwrap_or_default() as u8;
        out.set_vehicle_navi_curve_road_allowed(hda_fresh && (1..=3).contains(&link));
        out.set_vehicle_navi_controlled_access_road(
            hda_fresh && (link == 1 || controlled_segment),
        );
        out.set_vehicle_navi_mainline(hda_fresh && link == 1);
        out.set_vehicle_navi_expressway_mainline(hda_fresh && link == 5 && controlled_segment);
        let motorway = nav.hda.is_some()
            && nav.hda_timestamp > 0
            && now
                .checked_sub(nav.hda_timestamp)
                .is_some_and(|v| v <= 1_000_000_000)
            && link == 1;
        self.motorway_frames = if motorway {
            self.motorway_frames.saturating_add(1)
        } else {
            0
        };
        out.set_navi_motorway(self.motorway_frames >= 300);
        let sign = inputs
            .captured("ccnc_0x162")?
            .and_then(|v| v.get("SIGNS").copied())
            .unwrap_or_default() as u8;
        if sign == 24 && self.previous_sign != 24 {
            self.roundabout_frames = 2000;
        }
        self.previous_sign = sign;
        self.roundabout_frames = self.roundabout_frames.saturating_sub(1);
        self.tunnel_notice = if sign == 16 {
            6000
        } else {
            self.tunnel_notice.saturating_sub(1)
        };
        let tunnel = hda
            .and_then(|v| v.get("TunnelExist"))
            .is_some_and(|v| *v > 0.);
        self.tunnel_banned = tunnel && (self.tunnel_banned || self.tunnel_notice > 0);
        out.set_navi_tunnel(self.tunnel_hold && self.tunnel_banned);
        out.set_navi_roundabout(
            self.roundabout_hold
                && self.roundabout_frames > 0
                && out.reborrow_as_reader().get_v_ego() < 60. / 3.6,
        );
        self.junctions.update(
            inputs,
            nav,
            link,
            fork,
            hda_fresh,
            odometer,
            route_reset,
            tbt_pending,
            self.turn.anchor(),
            self.turn.anchor_odometer(),
            out.reborrow(),
        )?;
        self.turn
            .update_adasis_fallback(inputs, true, hda_fresh, link, odometer, out);
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    pub(in crate::brands::hyundai) fn update(
        &mut self,
        inputs: &Inputs,
        nav: &Input<'_>,
        odometer: f64,
        controlled_segment: bool,
        route_reset: u64,
        mut out: car_state::Builder<'_>,
    ) -> Result<(), Error> {
        let tbt_pending = self.update_tbt(inputs, nav, odometer, out.reborrow())?;
        self.update_post_events(
            inputs,
            nav,
            odometer,
            controlled_segment,
            route_reset,
            tbt_pending,
            out,
        )
    }
}

/// Port of `canfd_signals.py:ev4_mainline_lane_count`.
fn mainline_lane_count(inputs: &Inputs, now: u64) -> Result<u8, Error> {
    if !inputs.message_fresh(Channel::Pt, "CANFD_HDA_INFO_364", 16, now, 450_000_000) {
        return Ok(0);
    }
    let hda = inputs.values(Channel::Pt, "CANFD_HDA_INFO_364")?;
    if get(&hda, "LinkClass")? != 1. {
        return Ok(0);
    }
    if !inputs.message_fresh(Channel::Pt, "CANFD_NAVI_POSITION_363", 16, now, 450_000_000) {
        return Ok(0);
    }
    let position = inputs.values(Channel::Pt, "CANFD_NAVI_POSITION_363")?;
    let count = position.get("MAP_LANE_COUNT").copied().unwrap_or(0.) as u8;
    Ok(if (1..=5).contains(&count) { count } else { 0 })
}

fn drive_power(inputs: &Inputs, now: u64) -> Result<Option<f64>, Error> {
    let fresh = |name, age| -> Result<Option<Values>, Error> {
        inputs
            .message_fresh(Channel::Pt, name, 32, now, age)
            .then(|| inputs.values(Channel::Pt, name))
            .transpose()
    };
    if let Some(v) = fresh("EV4_DISPLAY_POWER_ESTIMATE", 450_000_000)? {
        return Ok(Some(get(&v, "DISPLAY_POWER_ESTIMATE")?));
    }
    let Some(front) = fresh("EV4_DRIVE_MOTOR_ESTIMATE", 150_000_000)? else {
        return Ok(None);
    };
    let torque_rpm = |v: &Values| -> Result<f64, Error> {
        Ok(get(v, "MOTOR_TORQUE_ESTIMATE")? * get(v, "MOTOR_SPEED")?)
    };
    let mut total = torque_rpm(&front)?;
    if let Some(rear) = fresh("EV4_REAR_DRIVE_MOTOR_ESTIMATE", 150_000_000)? {
        total += torque_rpm(&rear)?;
    } else if inputs.pt.raw.contains_key(&0x10a) {
        return Ok(None);
    }
    Ok(Some(total * std::f64::consts::TAU / 60_000.))
}

#[cfg(test)]
mod road_tests {
    use super::{mainline_lane_count, super::profile::Segment, Guidance, Input};
    use crate::brands::hyundai::{
        bus::CanBus,
        config::CarConfig,
        flags as f,
        parser_inputs::Inputs,
        wire::{values, Values},
    };
    use capnp::message::Builder;
    use openpilot_can::{Frame, Packet};
    use openpilot_cereal::car_capnp::car_state;
    use std::path::Path;

    fn ev4_inputs() -> Inputs {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "KIA_EV4".into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.756,
            steer_ratio: 16.,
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
        Inputs::new(&path, &cfg, 0).unwrap()
    }

    fn nav_input<'a>(hda: Option<&'a Values>, hda_ts: u64, now: u64) -> Input<'a> {
        Input {
            hda,
            hda_timestamp: hda_ts,
            last_update: now,
            hda_size: 16,
            metric: true,
            ..Input::default()
        }
    }

    #[test]
    fn a_future_motorway_does_not_change_the_current_road_class() {
        let mut nav = Guidance::default();
        let mut segment = Segment {
            road: 4,
            route: 1,
            path: 1,
            offset: 0,
        };
        nav.road_segment(10., &segment, false);
        segment.road = 1;
        segment.offset = 100;
        nav.road_segment(10., &segment, false);
        assert_eq!(nav.road_class(109.), Some(4));
        assert_eq!(nav.road_class(110.), Some(1));
        segment.offset = 8191;
        nav.road_segment(111., &segment, true);
        assert_eq!(nav.road_class(111.), None);
        segment.route = 2;
        nav.road_segment(112., &segment, false);
        assert_eq!(nav.road_class(112.), Some(1));
    }

    #[test]
    fn mainline_map_lane_count_requires_fresh_hda_link1_and_position_in_1_to_5() {
        for (map_byte, link, expected) in [
            (0x50u8, 1u8, 4u8),
            (0x54, 1, 5),
            (0xc8, 1, 2),
            (0x54, 2, 0),
            (0xff, 1, 0),
            (0x00, 1, 0),
        ] {
            let mut inputs = ev4_inputs();
            let now = 1_000_000_000;
            let mut pos = vec![0u8; 16];
            pos[14] = map_byte;
            pos[15] = 5;
            let mut hda = vec![0u8; 16];
            hda[8] = link;
            inputs
                .update(&[Packet {
                    mono_time: now,
                    frames: vec![
                        Frame {
                            address: 0x363,
                            bus: 0,
                            data: pos.clone(),
                        },
                        Frame {
                            address: 0x364,
                            bus: 0,
                            data: hda.clone(),
                        },
                    ],
                }])
                .unwrap();
            assert_eq!(
                mainline_lane_count(&inputs, now).unwrap(),
                expected,
                "map_byte={map_byte:#x} link={link}"
            );
            // Stale 0x364 (>450ms) clears mapped lane count
            inputs
                .update(&[Packet {
                    mono_time: now + 500_000_000,
                    frames: vec![Frame {
                        address: 0x363,
                        bus: 0,
                        data: pos,
                    }],
                }])
                .unwrap();
            assert_eq!(mainline_lane_count(&inputs, now + 500_000_000).unwrap(), 0);
        }
    }

    #[test]
    fn expressway_requires_fresh_link_five_and_controlled_segment() {
        let inputs = ev4_inputs();
        let stamp = 1_000_000_000;
        for (link, controlled, age, expected) in [
            (5., true, 0, true),
            (5., false, 0, false),
            (5., true, 3_000_000_000, false),
            (2., true, 0, false),
            (3., true, 0, false),
        ] {
            let hda = values(&[("LinkClass", link), ("Frwinfo", 0.)]);
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            Guidance::default()
                .update(
                    &inputs,
                    &nav_input(Some(&hda), stamp, stamp + age),
                    0.,
                    controlled,
                    0,
                    ret.reborrow(),
                )
                .unwrap();
            assert_eq!(ret.into_reader().get_vehicle_navi_expressway_mainline(), expected);
        }
    }

    #[test]
    fn mainline_and_motorway_follow_fresh_link_class_1_and_300_frame_confirm() {
        let inputs = ev4_inputs();
        let mut guidance = Guidance::default();
        let hda1 = values(&[("LinkClass", 1.), ("Frwinfo", 0.)]);
        let hda2 = values(&[("LinkClass", 2.), ("Frwinfo", 0.)]);

        for i in 1..=300u64 {
            let now = 1_000_000_000 + i * 10_000_000;
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            guidance
                .update(&inputs, &nav_input(Some(&hda1), now, now), 0., false, 0, ret.reborrow())
                .unwrap();
            let r = ret.into_reader();
            assert!(r.get_vehicle_navi_mainline());
            assert_eq!(r.get_navi_motorway(), i >= 300);
        }

        // Age > 1s drops navi_motorway immediately while <=2s keeps vehicle_navi_mainline
        let stale_ts = 5_000_000_000;
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        guidance
            .update(
                &inputs,
                &nav_input(Some(&hda1), stale_ts, stale_ts + 1_500_000_000),
                0.,
                false,
                0,
                ret.reborrow(),
            )
            .unwrap();
        let r = ret.into_reader();
        assert!(r.get_vehicle_navi_mainline());
        assert!(!r.get_navi_motorway());

        // LinkClass 2 clears both mainline and motorway
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        guidance
            .update(
                &inputs,
                &nav_input(Some(&hda2), stale_ts + 1_600_000_000, stale_ts + 1_600_000_000),
                0.,
                false,
                0,
                ret.reborrow(),
            )
            .unwrap();
        let r = ret.into_reader();
        assert!(!r.get_vehicle_navi_mainline());
        assert!(!r.get_navi_motorway());
        assert!(r.get_vehicle_navi_curve_road_allowed());
    }
}
