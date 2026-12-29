//! carrot 51058773 `canfd_signals.py`: optional Hyundai CAN-FD observations,
//! each with an explicit length and freshness.
use super::{parser_inputs::Channel, parser_inputs::Inputs, wire::Values, Error};
use openpilot_cereal::car_capnp::car_state::VehicleDriveMode;

pub const EV4_STOP_MAX_AGE_NS: u64 = 60_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ev4StopMotion {
    pub wheel_stamp: u64,
    pub reversing: bool,
    pub stationary: bool,
    pub forward: bool,
}

/// carrot `fresh_values`: the message values when the parser has no bus timeout,
/// the last frame has `size` bytes and it arrived within `max_age` ns of `now`.
pub fn fresh_values(
    inputs: &Inputs,
    channel: Channel,
    name: &str,
    size: usize,
    now: u64,
    max_age: u64,
) -> Result<Option<Values>, Error> {
    if !inputs.message_fresh(channel, name, size, now, max_age) {
        return Ok(None);
    }
    inputs.values(channel, name).map(Some)
}

/// Wayon display only. EV4 0x205 arrives every 200 ms. A missing sample must
/// never be interpreted as the valid zero code for My Drive.
pub fn ev4_drive_mode(inputs: &Inputs, now: u64) -> Option<VehicleDriveMode> {
    let name = "EV4_RX_205";
    if inputs.pt.bus != 0 || !inputs.message_fresh(Channel::Pt, name, 24, now, 600_000_000) {
        return None;
    }
    Some(match inputs.pt.signal(name, "DRIVE_MODE").ok()? {
        0.0 => VehicleDriveMode::MyDrive,
        1.0 => VehicleDriveMode::Snow,
        2.0 => VehicleDriveMode::Normal,
        4.0 => VehicleDriveMode::Eco,
        5.0 => VehicleDriveMode::Sport,
        10.0 => VehicleDriveMode::Gt,
        _ => return None,
    })
}

/// EV4 low-speed wheel direction and standstill observation from accepted ECAN
/// frames only. EV4 wheel speed is unsigned, including in D.
pub fn ev4_stop_motion(inputs: &Inputs, now: u64) -> Option<Ev4StopMotion> {
    if inputs.pt.dbc.names.get("WHEEL_SPEEDS") != Some(&0xA0)
        || inputs.pt.dbc.names.get("TCS") != Some(&0x175)
        || inputs.pt.dbc.names.get("ESP_STATUS") != Some(&0x60)
    {
        return None;
    }
    let _wheels =
        fresh_values(inputs, Channel::Pt, "WHEEL_SPEEDS", 24, now, EV4_STOP_MAX_AGE_NS).ok()??;
    let tcs = fresh_values(inputs, Channel::Pt, "TCS", 24, now, EV4_STOP_MAX_AGE_NS).ok()??;
    let esp = fresh_values(inputs, Channel::Pt, "ESP_STATUS", 32, now, EV4_STOP_MAX_AGE_NS).ok()??;
    let std_still = *tcs.get("ESC_StdStillVal")?;
    let avh = *esp.get("AVH_Sta")?;
    if !(std_still == 0. || std_still == 1.) || !(avh == 0. || avh == 1.) {
        return None;
    }
    let raw = inputs.pt.raw.get(&0xA0)?;
    if raw.len() != 24 {
        return None;
    }
    // kia_ev4_rx_bus0: WHEEL_DIRECTION_3 and _4 occupy bits 60..61 and 62..63.
    let directions = raw[7] >> 4;
    Some(Ev4StopMotion {
        wheel_stamp: inputs.stamp(Channel::Pt, "WHEEL_SPEEDS"),
        reversing: directions == 0xA,
        stationary: directions == 0 && std_still == 1.,
        forward: directions == 0x5,
    })
}

/// Until the accelerator is captured, EV4 gear zero is only a default.
/// Require an accepted ECAN 0x35 with P in the last two 50 Hz periods.
pub fn ev4_park_sample(inputs: &Inputs, now: u64) -> Option<(u64, u8)> {
    let stamp = inputs.captured_stamp("accelerator");
    if stamp == 0
        || inputs.pt.bus != 0
        || inputs.pt.dbc.names.get("ACCELERATOR") != Some(&0x35)
        || !inputs.message_fresh(Channel::Pt, "ACCELERATOR", 32, now, 40_000_000)
        || inputs.stamp(Channel::Pt, "ACCELERATOR") != stamp
    {
        return None;
    }
    let data = inputs.pt.raw.get(&0x35)?;
    // EV4 uses bits 17..23, not the generic DBC's full byte.
    (data[24] & 7 == 0).then_some((stamp, data[2] >> 1))
}

/// Front-corner BSD (0x1E5): `None` while the channel was never admitted; an
/// admitted channel that goes stale blocks both sides (loss is not clearance).
pub fn front_bsd(inputs: &Inputs, now: u64) -> Result<Option<[bool; 2]>, Error> {
    let Some(&(channel, name)) = inputs.captures.get("blindspots_front_corner_1") else {
        return Ok(None);
    };
    Ok(Some(
        match fresh_values(inputs, channel, name, 16, now, 150_000_000)? {
            Some(values) => [
                values.get("INDICATOR_LEFT").is_some_and(|v| *v != 0.),
                values.get("INDICATOR_RIGHT").is_some_and(|v| *v != 0.),
            ],
            None => [true, true],
        },
    ))
}

/// 0x125 carries an unsigned rate magnitude on the shared CAN-FD layout; its
/// direction comes from the same sensor's angle change.
#[derive(Default)]
pub struct SteeringRateSign {
    angle: Option<f64>,
    stamp: u64,
    sign: f64,
}

impl SteeringRateSign {
    pub fn update(&mut self, inputs: &Inputs, now: u64) -> Result<f64, Error> {
        let Some(values) = fresh_values(
            inputs,
            Channel::Pt,
            "STEERING_SENSORS",
            16,
            now,
            150_000_000,
        )?
        else {
            *self = Self::default();
            return Ok(0.);
        };
        let stamp = inputs.stamp(Channel::Pt, "STEERING_SENSORS");
        let angle = -values.get("STEERING_ANGLE").copied().unwrap_or(0.);
        if stamp > self.stamp {
            match self.angle {
                Some(previous) if stamp - self.stamp <= 150_000_000 => {
                    let delta = angle - previous;
                    if delta.abs() > 1e-3 {
                        self.sign = delta.signum();
                    }
                }
                _ => self.sign = 0.,
            }
            self.angle = Some(angle);
            self.stamp = stamp;
        }
        Ok(values.get("STEERING_RATE").copied().unwrap_or(0.) * self.sign)
    }
}

/// carrot `carstate.py` reads `cp.vl["STEERING_SENSORS"]["STEERING_RATE"]`
/// before deriving the sign, and that read registers 0x125 on every CAN-FD
/// car. Angle-control cars (EV4) take their angle from MDPS, so nothing else
/// registers 0x125 for them; without this read the rate stayed 0.
pub fn steering_rate(
    inputs: &mut Inputs,
    sign: &mut SteeringRateSign,
    now: u64,
    latest: u64,
) -> Result<f64, Error> {
    inputs.signal(Channel::Pt, "STEERING_SENSORS", "STEERING_RATE", now)?;
    sign.update(inputs, latest)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{
        bus::CanBus,
        cluster_buttons::checksum,
        config::CarConfig,
        flags as f,
        wire::{values, CanWriter},
    };
    use openpilot_can::{Frame, Packet};
    use std::path::Path;

    fn ev4_config() -> CarConfig {
        CarConfig {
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
        }
    }

    #[test]
    fn ev4_park_sample_needs_captured_fresh_physical_p() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut inputs = Inputs::new(&path, &ev4_config(), 0).unwrap();
        inputs.pt.add("ACCELERATOR", None, true, 0).unwrap();
        let mut now = 1_000_000_000_u64;
        for (gear, captured) in [(0, false), (5, true), (4, true), (0, true)] {
            now += 20_000_000;
            if captured {
                inputs
                    .captures
                    .insert("accelerator", (Channel::Pt, "ACCELERATOR"));
            }
            let mut data = vec![0_u8; 32];
            data[24] = gear;
            data[2] = 254;
            let crc = checksum(0x35, &data);
            data[..2].copy_from_slice(&crc.to_le_bytes());
            let frame = Frame {
                address: 0x35,
                bus: 0,
                data,
            };
            inputs
                .update(&[Packet {
                    mono_time: now,
                    frames: vec![frame],
                }])
                .unwrap();
            let expected = (gear == 0 && captured).then_some((now, 127));
            assert_eq!(ev4_park_sample(&inputs, now), expected);
        }
        assert_eq!(ev4_park_sample(&inputs, now + 40_000_000), Some((now, 127)));
        assert_eq!(ev4_park_sample(&inputs, now + 40_000_001), None);
        assert_eq!(ev4_park_sample(&inputs, now - 1), None);
        inputs.pt.raw.get_mut(&0x35).unwrap().truncate(16);
        assert_eq!(ev4_park_sample(&inputs, now), None);
    }

    #[test]
    fn ev4_drive_mode_requires_fresh_full_ecan_frame() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut inputs = Inputs::new(&path, &ev4_config(), 0).unwrap();
        let mut now = 1_000_000_000;
        assert_eq!(ev4_drive_mode(&inputs, now), None);
        use VehicleDriveMode::*;
        for (bus, size, byte, expected) in [
            (1, 24, 4, None),
            (0, 24, 4, Some(Eco)),
            (0, 24, 2, Some(Normal)),
            (0, 24, 5, Some(Sport)),
            (0, 24, 1, Some(Snow)),
            (0, 24, 10, Some(Gt)),
            (0, 24, 0, Some(MyDrive)),
            (0, 8, 0, None),
            (0, 24, 255, None),
        ] {
            now += 200_000_000;
            let mut data = vec![0; size];
            data[3] = byte;
            inputs
                .update(&[Packet {
                    mono_time: now,
                    frames: vec![Frame {
                        address: 0x205,
                        bus,
                        data,
                    }],
                }])
                .unwrap();
            assert_eq!(ev4_drive_mode(&inputs, now), expected);
            assert_eq!(ev4_drive_mode(&inputs, now + 600_000_000), expected);
            assert_eq!(ev4_drive_mode(&inputs, now + 600_000_001), None);
            assert_eq!(ev4_drive_mode(&inputs, now - 1), None);
        }
    }

    fn wheel_frame(writer: &mut CanWriter, direction: u8) -> Frame {
        let mut frame = writer.frame("WHEEL_SPEEDS", 0, &Values::new(), None).unwrap();
        frame.data[7] = direction;
        let crc = checksum(frame.address, &frame.data).to_le_bytes();
        frame.data[..2].copy_from_slice(&crc);
        frame
    }

    #[test]
    fn ev4_stop_motion_checks_directions_freshness_length_and_signal_values() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut inputs = Inputs::new(&path, &ev4_config(), 0).unwrap();
        for name in ["WHEEL_SPEEDS", "TCS", "ESP_STATUS"] {
            inputs.pt.add(name, None, false, 0).unwrap();
        }
        let mut writer = CanWriter::from_dbc(std::sync::Arc::clone(&inputs.pt.dbc));
        let mut now = 1_000_000_000_u64;

        for direction in [0x00_u8, 0x20, 0x50, 0x60, 0x80, 0x90, 0xa0, 0xaf, 0xf0] {
            now += 20_000_000;
            let frames = vec![
                wheel_frame(&mut writer, direction),
                writer
                    .frame("TCS", 0, &values(&[("ESC_StdStillVal", 1.)]), None)
                    .unwrap(),
                writer
                    .frame("ESP_STATUS", 0, &values(&[("AVH_Sta", 0.)]), None)
                    .unwrap(),
            ];
            inputs
                .update(&[Packet {
                    mono_time: now,
                    frames,
                }])
                .unwrap();
            assert_eq!(
                ev4_stop_motion(&inputs, now),
                Some(Ev4StopMotion {
                    wheel_stamp: now,
                    reversing: matches!(direction, 0xa0 | 0xaf),
                    stationary: direction == 0x00,
                    forward: direction == 0x50,
                }),
                "direction={direction:#x}"
            );
        }

        // Exact 60 ms boundary is fresh; 60 ms + 1 ns is stale.
        assert!(ev4_stop_motion(&inputs, now + EV4_STOP_MAX_AGE_NS).is_some());
        assert!(ev4_stop_motion(&inputs, now + EV4_STOP_MAX_AGE_NS + 1).is_none());
        // Future timestamp (now < stamp) is rejected.
        assert!(ev4_stop_motion(&inputs, now - 1).is_none());

        // ESC_StdStillVal = 2 or AVH_Sta = 2 -> invalid -> None.
        now += 20_000_000;
        inputs
            .update(&[Packet {
                mono_time: now,
                frames: vec![
                    wheel_frame(&mut writer, 0x00),
                    writer
                        .frame("TCS", 0, &values(&[("ESC_StdStillVal", 2.)]), None)
                        .unwrap(),
                    writer
                        .frame("ESP_STATUS", 0, &values(&[("AVH_Sta", 0.)]), None)
                        .unwrap(),
                ],
            }])
            .unwrap();
        assert!(ev4_stop_motion(&inputs, now).is_none());

        // Wrong frame length (truncated raw) -> None.
        now += 20_000_000;
        inputs
            .update(&[Packet {
                mono_time: now,
                frames: vec![
                    wheel_frame(&mut writer, 0x50),
                    writer
                        .frame("TCS", 0, &values(&[("ESC_StdStillVal", 0.)]), None)
                        .unwrap(),
                    writer
                        .frame("ESP_STATUS", 0, &values(&[("AVH_Sta", 1.)]), None)
                        .unwrap(),
                ],
            }])
            .unwrap();
        assert!(ev4_stop_motion(&inputs, now).is_some());
        inputs.pt.raw.get_mut(&0xA0).unwrap().pop();
        assert!(ev4_stop_motion(&inputs, now).is_none());
    }

    #[test]
    fn steering_rate_registers_0x125_for_angle_control_cars() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let mut config = ev4_config();
        config.flags |= f::ANGLE_CONTROL;
        // Angle-control cars read their angle from MDPS, so nothing else
        // registers STEERING_SENSORS: the sign update alone never sees 0x125.
        let mut before = Inputs::new(&path, &config, 0).unwrap();
        let mut inputs = Inputs::new(&path, &config, 0).unwrap();
        let mut writer = CanWriter::from_dbc(std::sync::Arc::clone(&inputs.pt.dbc));
        let (mut before_sign, mut sign) =
            (SteeringRateSign::default(), SteeringRateSign::default());
        let mut now = 1_000_000_000_u64;
        let (mut before_rates, mut rates) = (Vec::new(), Vec::new());
        // STEERING_ANGLE is reported negated: -12 -> 12 deg, -13 -> 13 deg.
        for (angle, rate) in [(-10., 40.), (-12., 40.), (-13., 20.), (-11., 60.)] {
            now += 10_000_000;
            let frame = writer
                .frame(
                    "STEERING_SENSORS",
                    0,
                    &values(&[("STEERING_ANGLE", angle), ("STEERING_RATE", rate)]),
                    None,
                )
                .unwrap();
            let packet = [Packet {
                mono_time: now,
                frames: vec![frame],
            }];
            before.update(&packet).unwrap();
            inputs.update(&packet).unwrap();
            before_rates.push(before_sign.update(&before, now).unwrap());
            rates.push(steering_rate(&mut inputs, &mut sign, now, now).unwrap());
        }
        assert_eq!(before_rates, [0., 0., 0., 0.]);
        assert!(!before.pt.states.contains_key(&0x125));
        // The first frame arrives before registration and the second has no
        // previous angle; then the angle rises (+) and falls (-).
        assert_eq!(rates, [0., 0., 20., -60.]);
        assert!(inputs.pt.states.contains_key(&0x125));
    }
}
