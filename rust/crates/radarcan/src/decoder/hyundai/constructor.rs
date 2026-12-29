use super::{group3, identity, Hyundai};
use crate::{
    base::Base,
    databases::Databases,
    decoder::Config,
    integer_set::IntegerSet,
    point::{Point, Source},
    reader::Reader,
    settings::Settings,
    Error,
};

pub struct Environment<'a, C, E, S> {
    pub databases: &'a mut Databases,
    pub clock: &'a mut C,
    pub emit: &'a mut E,
    pub settings: &'a mut S,
}

impl<C: FnMut() -> u64, E: FnMut(&str), S: Settings> Environment<'_, C, E, S> {
    fn reader(
        &mut self,
        name: &str,
        first: u32,
        count: u32,
        required: u32,
        bus: i64,
        frequency: f64,
        ignore_counter: bool,
    ) -> Result<Reader, Error> {
        Reader::with_options(
            self.databases,
            name,
            (first..first + count).map(|address| {
                (
                    address,
                    if address < first + required {
                        frequency
                    } else {
                        f64::NAN
                    },
                )
            }),
            bus,
            ignore_counter,
            self.clock,
            self.emit,
        )
    }

    fn buses(&mut self, config: &Config) -> Result<(i64, i64, i64), Error> {
        let offset = (i64::try_from(config.safety_count).map_err(|_| Error::IntegerOverflow)? - 1)
            .checked_mul(4)
            .ok_or(Error::IntegerOverflow)?;
        let (a, e) = if config.flags & 1 != 0 && self.settings.integer("HyundaiCameraSCC")? == 0 {
            (0, 1)
        } else {
            (1, 0)
        };
        Ok((a + offset, e + offset, 2 + offset))
    }

    fn corner(
        &mut self,
        config: &Config,
        enabled: bool,
        name: &str,
        first: u32,
        count: u32,
        label: &str,
    ) -> Result<Option<Reader>, Error> {
        if !enabled || config.flags & 8192 == 0 {
            return Ok(None);
        }
        if !self.databases.exists(name) {
            (self.emit)(&format!(
                "RadarInterface: missing {name}.dbc, {label} corner radar disabled\n"
            ));
            return Ok(None);
        }
        let (bus, _, _) = self.buses(config)?;
        Ok(Some(self.reader(name, first, count, count, bus, 33., false)?))
    }
}

impl Hyundai {
    pub fn new<C: FnMut() -> u64, E: FnMut(&str), S: Settings>(
        config: &Config,
        base: &mut Base,
        pt: Option<&str>,
        environment: &mut Environment<'_, C, E, S>,
    ) -> Result<Self, Error> {
        let ev4 = config.candidate == "KIA_EV4";
        let canfd = config.flags & 8192 != 0;
        let group4 = !canfd && config.ext_flags & (1 << 15) != 0;
        let group1 = canfd && config.ext_flags & (1 << 7) != 0;
        let group3_enabled = canfd && !group1 && config.ext_flags & (1 << 11) != 0;
        let (first, count) = if group1 {
            (0x210, 16)
        } else if group3_enabled {
            (0x400, 30)
        } else if canfd {
            (0x3a5, 32)
        } else if group4 {
            (0x500, 8)
        } else {
            (0x500, 64)
        };
        let required = if !canfd && !group4 { 32 } else { count };
        let track_mode = environment.settings.integer("EnableRadarTracks")?;
        let tracks = track_mode >= 1;
        let bosch = if tracks && config.ext_flags & (1 << 17) != 0 {
            let (a, e, cam) = environment.buses(config)?;
            Some(
                super::bosch::receiver::Receiver::new(super::bosch::provider::Config {
                    bus: i32::try_from(if config.ext_flags & (1 << 18) != 0 {
                        a
                    } else {
                        cam
                    })
                    .map_err(|_| Error::IntegerOverflow)?,
                    camera_bus: i32::try_from(a).map_err(|_| Error::IntegerOverflow)?,
                    scc_bus: i32::try_from(if config.flags & 8 != 0 { cam } else { e })
                        .map_err(|_| Error::IntegerOverflow)?,
                    ..super::bosch::provider::Config::default()
                })
                .map_err(Error::BoschValue)?,
            )
        } else {
            None
        };
        let corner235 = config.ext_flags & (1 << 12) != 0
            && environment.settings.integer("EnableCornerRadar")? > 0;
        let corner180 = config.ext_flags & (1 << 13) != 0
            && environment.settings.integer("EnableCornerRadar")? > 0;
        let rcp_tracks = if tracks && bosch.is_none() {
            (environment.emit)("RadarInterface: RadarTracks...\n");
            let (name, bus) = if canfd {
                let (bus, _, _) = environment.buses(config)?;
                ("hyundai_canfd_radar_generated", bus)
            } else if group4 {
                ("hyundai_kia_denso_front_radar_generated", 1)
            } else {
                ("hyundai_kia_mando_front_radar_generated", 1)
            };
            let mut reader = environment.reader(name, first, count, required, bus, 20., false)?;
            if !canfd && !group4 {
                reader.parser.set_enforce_size(true);
            }
            Some(reader)
        } else {
            None
        };
        let mut rcp_corner_objects = environment.corner(
            config,
            corner235,
            "hyundai_canfd_corner_radar_235_generated",
            0x235,
            20,
            "0x235",
        )?;
        if ev4 {
            if let Some(reader) = &mut rcp_corner_objects {
                reader.parser.set_enforce_size(true);
            }
        }
        let rcp_corner_objects_180 = environment.corner(
            config,
            corner180,
            "hyundai_canfd_corner_radar_180_generated",
            0x180,
            5,
            "0x180",
        )?;
        let rcp_scc = if bosch.is_none() && tracks && !canfd && config.flags & 8 == 0 {
            None
        } else {
            let (_, e, cam) = environment.buses(config)?;
            let address = if canfd { 416 } else { 0x420 };
            (environment.emit)(&format!("$$$$$$$$ ECAN =  {e}\n"));
            let bus = if config.flags & 8 != 0 { cam } else { e };
            Some(environment.reader(
                pt.ok_or(Error::Contract("Hyundai powertrain DBC metadata absent"))?,
                address,
                1,
                1,
                bus,
                50.,
                ev4,
            )?)
        };
        let corners_available = rcp_corner_objects.is_some() || rcp_corner_objects_180.is_some();
        let radar_off_can = config.unavailable && !corners_available && bosch.is_none();
        (environment.emit)(&format!("RadarInterface: radarUnavailable={} radarTracks={} group4={} corner235={} corner180={} corner430=False radarOffCan={}\n",
            python_bool(config.unavailable),python_bool(tracks),python_bool(group4),python_bool(rcp_corner_objects.is_some()),
            python_bool(rcp_corner_objects_180.is_some()),python_bool(radar_off_can)));
        if rcp_tracks.is_some() {
            let total = count * if group1 { 2 } else { 1 };
            for slot in 32..32 + total {
                base.pts.insert(
                    u64::from(slot),
                    Point {
                        track_id: u64::from(slot),
                        ..Point::default()
                    },
                );
            }
        }
        if rcp_scc.is_some() {
            base.pts.insert(
                0,
                Point {
                    radar_source: Source::Scc,
                    ..Point::default()
                },
            );
        }
        for (enabled, first, count, source) in [
            (rcp_corner_objects.is_some(), 200, 20, Source::Corner235),
            (rcp_corner_objects_180.is_some(), 240, 10, Source::Corner180),
        ] {
            if enabled {
                for slot in first..first + count {
                    base.pts.insert(
                        slot,
                        Point {
                            track_id: slot,
                            radar_source: source,
                            ..Point::default()
                        },
                    );
                }
            }
        }
        Ok(Self {
            canfd,
            radar_group1: group1,
            radar_group3: group3_enabled,
            radar_group4: group4,
            radar_start_addr: first,
            radar_msg_count: count,
            radar_required_msg_count: required,
            has_optional_tracks: count > required,
            optional_tracks_active: false,
            optional_tracks_wait: 0,
            radar_tracks: tracks,
            radar_track_mode: track_mode,
            bosch,
            corner_object_tracks: corner235,
            corner_object_180_tracks: corner180,
            corner_object_430_tracks: false,
            rcp_tracks,
            rcp_scc,
            ev4_corner_published_ns: (ev4 && rcp_corner_objects.is_some()).then_some(0),
            rcp_corner_objects,
            rcp_corner_objects_180,
            updated_tracks: IntegerSet::default(),
            updated_scc: IntegerSet::default(),
            updated_corner_objects: IntegerSet::default(),
            updated_corner_objects_180: IntegerSet::default(),
            updated_corner_objects_430: IntegerSet::default(),
            corner_object_missed_updates: 0,
            corner_object_180_missed_updates: 0,
            corner_object_430_missed_updates: 0,
            corner_object_track_ids: identity::TrackIds::default(),
            group3_track_ids: group3::TrackIds::default(),
            trigger_msg_tracks: first + required - 1,
            trigger_msg_scc: if canfd { 416 } else { 0x420 },
            trigger_msg_corner_objects: 0x248,
            trigger_msg_corner_objects_180: 0x184,
            trigger_msg_corner_objects_430: 0x447,
            corner_objects_available: corners_available,
            radar_off_can,
            track_id: 0,
            v_rel_last: 0.,
            d_rel_last: 0.,
        })
    }
}

fn python_bool(value: bool) -> &'static str {
    if value {
        "True"
    } else {
        "False"
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_can::{packer::Packer, Frame, Packet};
    use std::path::PathBuf;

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

    fn build_hyundai(candidate: &str, flags: u32, ext_flags: u32) -> Result<Hyundai, Error> {
        let mut databases = Databases::new(dbc_dir());
        let mut clock = || 1_000_000_000_u64;
        let mut emit = |_: &str| {};
        let mut settings = TestSettings {
            tracks: 0,
            corner: 1,
        };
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
        Hyundai::new(
            &config,
            &mut base,
            Some("hyundai_canfd_generated"),
            &mut Environment {
                databases: &mut databases,
                clock: &mut clock,
                emit: &mut emit,
                settings: &mut settings,
            },
        )
    }

    #[test]
    fn ev4_enforces_32_byte_size_on_corner_235_and_ignores_scc_counter() -> Result<(), Error> {
        let mut ev4 = build_hyundai("KIA_EV4", 8192 | 2048, 1 << 12)?;
        let corner = ev4
            .rcp_corner_objects
            .as_mut()
            .expect("EV4 0x235 corner reader enabled");
        assert!(corner.parser.states.values().all(|state| state.enforce_size));
        assert_eq!(corner.bus, 1);

        // Short 8-byte frame sharing address 0x235 is rejected on EV4.
        let mut seen = IntegerSet::default();
        corner.update(
            &[Packet {
                mono_time: 1_030_000_000,
                frames: vec![Frame {
                    address: 0x235,
                    data: vec![0u8; 8],
                    bus: 1,
                }],
            }],
            &mut seen,
        )?;
        assert!(seen.is_empty());
        assert!(corner.parser.successful_addresses().is_empty());

        // Exact 32-byte 0x235 corner object frame is accepted and decoded.
        let mut corner_packer = Packer::new(std::sync::Arc::clone(&corner.parser.dbc));
        let frame_32 = corner_packer.pack_address(
            0x235,
            &[
                ("OBJ_QUAL_LEVEL", 80.),
                ("OBJ_AGE", 10.),
                ("OBJ_OBJECT_ID", 5.),
                ("OBJ_REL_POS_X", 24.5),
                ("OBJ_REL_POS_Y", -3.2),
                ("OBJ_REL_VEL_X", -4.0),
                ("OBJ_REL_VEL_Y", 0.5),
            ],
            None,
        )?;
        assert_eq!(frame_32.len(), 32);
        corner.update(
            &[Packet {
                mono_time: 1_060_000_000,
                frames: vec![Frame {
                    address: 0x235,
                    data: frame_32,
                    bus: 1,
                }],
            }],
            &mut seen,
        )?;
        assert!(seen.contains(0x235));
        assert!((corner.signal(0x235, "OBJ_REL_POS_X")? - 24.5).abs() < 0.06);

        // EV4 SCC_CONTROL ignores counter jumps while non-EV4 rejects them.
        let mut non_ev4 = build_hyundai("HYUNDAI_IONIQ_5_PE", 8192, 1 << 12)?;
        assert!(!non_ev4
            .rcp_corner_objects
            .as_ref()
            .expect("non-EV4 0x235 corner reader enabled")
            .parser
            .states[&0x235]
            .enforce_size);

        let ev4_scc = ev4.rcp_scc.as_mut().expect("EV4 SCC reader");
        let non_ev4_scc = non_ev4.rcp_scc.as_mut().expect("non-EV4 SCC reader");
        assert!(ev4_scc.parser.states[&416].ignore_counter);
        assert!(!non_ev4_scc.parser.states[&416].ignore_counter);
        let scc_bus = u8::try_from(ev4_scc.bus).expect("valid SCC bus");
        assert_eq!(ev4_scc.bus, non_ev4_scc.bus);

        let mut scc_packer = Packer::new(std::sync::Arc::clone(&ev4_scc.parser.dbc));
        let mut ev4_seen = IntegerSet::default();
        let mut non_ev4_seen = IntegerSet::default();
        for (idx, counter) in [0.0_f64, 10., 20., 30., 40., 50.].into_iter().enumerate() {
            let data = scc_packer.pack_address(
                416,
                &[
                    ("COUNTER", counter),
                    ("ACC_ObjDist", 35.0),
                    ("ACC_ObjRelSpd", -2.5),
                ],
                None,
            )?;
            let packet = Packet {
                mono_time: 1_000_000_000 + (idx as u64 + 1) * 20_000_000,
                frames: vec![Frame {
                    address: 416,
                    data,
                    bus: scc_bus,
                }],
            };
            ev4_scc.update(std::slice::from_ref(&packet), &mut ev4_seen)?;
            non_ev4_scc.update(&[packet], &mut non_ev4_seen)?;
        }
        assert!(ev4_scc.parser.can_valid());
        assert_eq!(ev4_scc.parser.states[&416].counter_fail, 0);
        assert!((ev4_scc.signal(416, "ACC_ObjDist")? - 35.0).abs() < 0.2);

        assert!(!non_ev4_scc.parser.can_valid());
        assert_eq!(non_ev4_scc.parser.states[&416].counter_fail, 5);
        Ok(())
    }
}
