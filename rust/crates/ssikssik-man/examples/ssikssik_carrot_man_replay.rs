//! Offline replay of `openpilot-ssikssik-man` (`CarrotServ` + `NavigationRuntime` + `RouteState` + `VisionCurveSpeed`).
//!
//! Reads raw concatenated Cap'n Proto `cereal::Event` messages from stdin until EOF,
//! initializes `Owner` from `initData.params`, maintains topic state matching
//! `carrot-man/src/native/actor.rs` and `actor_tick.rs`, and ticks on each recorded
//! `carrotMan` publication timestamp (or `--cadence model` for `modelV2` ticks).
//! Emits one JSON line per tick to stdout.
//!
//! Usage:
//!   ssikssik_carrot_man_replay [--geos PATH] [--cadence carrot|model] < events.capnp > out.jsonl

use capnp::{message::ReaderOptions, serialize};
use openpilot_ssikssik_man::{
    curve::{curve_speed, CurveInput, VisionCurveSpeed},
    geos::Geos,
    native::bus,
    owner::Owner,
    route::{RouteInput, RouteRef},
    serv::{settings::Settings, types::LaneGuide, TickInput},
    sources::Source,
    wire, Error,
};
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::state::{Options, State};
use openpilot_params::Params;
use serde::Serialize;
use std::{
    collections::BTreeMap,
    env,
    fmt::Write as _,
    fs,
    io::{self, BufReader, BufWriter, Read, Write},
    path::PathBuf,
};
use tempfile::TempDir;

struct RecordingReader<R> {
    inner: R,
    buf: Vec<u8>,
}

impl<R: Read> Read for RecordingReader<R> {
    fn read(&mut self, dst: &mut [u8]) -> io::Result<usize> {
        let n = self.inner.read(dst)?;
        self.buf.extend_from_slice(&dst[..n]);
        Ok(n)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Cadence {
    CarrotMan,
    ModelV2,
}

#[derive(Serialize)]
struct CandidateRow {
    source: String,
    speed_kph: f32,
    target_kph: f32,
    distance_m: f32,
}

#[derive(Serialize)]
struct ReplayRow {
    mono_ns: u64,
    active_carrot: i32,
    n_road_limit_speed: i32,
    v_turn_speed: i32,
    x_turn_info: i32,
    x_dist_to_turn: i32,
    x_spd_type: i32,
    x_spd_limit: i32,
    x_spd_dist: i32,
    atc_type: String,
    vehicle_navi_atc_active: bool,
    atc_state: i64,
    desired_speed: i32,
    desired_source: String,
    v_cruise_target: f64,
    route_speed: f64,
    external_route_active: bool,
    vehicle_navi_active: bool,
    vehicle_navi_speed: i32,
    vehicle_navi_section_active: bool,
    vehicle_navi_available: bool,
    vehicle_navi_curve_current_speed: f32,
    vehicle_navi_curve_is_ramp: bool,
    vehicle_navi_junction_type: u8,
    vehicle_navi_junction_side: u8,
    vehicle_navi_junction_distance: i32,
    position_source: String,
    x_pos_lat: f32,
    x_pos_lon: f32,
    x_pos_angle: f32,
    x_pos_speed: f32,
    traffic_state: i32,
    decel_provider: String,
    deceleration_candidates_count: usize,
    deceleration_candidates: Vec<CandidateRow>,
}

struct ReplayRuntime {
    _temp_dir: TempDir,
    state: State,
    owner: Owner,
    vision: VisionCurveSpeed,
    gps: &'static str,
    onroad: bool,
    curve_factor: f64,
    curve_response: f64,
    last_tick_ns: u64,
}

impl ReplayRuntime {
    fn from_init(
        init: openpilot_cereal::log_capnp::init_data::Reader<'_>,
    ) -> Result<Self, Box<dyn std::error::Error>> {
        let temp_dir = tempfile::tempdir()?;
        let params_dir = temp_dir.path().join("d");
        fs::create_dir_all(&params_dir)?;
        for entry in init.get_params()?.get_entries()?.iter() {
            let Ok(key_reader) = entry.get_key() else {
                continue;
            };
            let Ok(key) = key_reader.to_str() else {
                continue;
            };
            let Some(info) = openpilot_params::metadata(key) else {
                continue;
            };
            if let Ok(value) = entry.get_value() {
                fs::write(params_dir.join(info.name), value)?;
            }
        }
        let params = Params::open(temp_dir.path(), "d")?;
        let gps = if params.get_bool("UbloxAvailable")? {
            "gpsLocationExternal"
        } else {
            "gpsLocation"
        };
        let onroad = params.get_bool("IsOnroad").unwrap_or(false);
        let curve_factor = Settings::curve_factor(&params)?;
        let curve_response = Settings::curve_response(&params)?;
        let settings = Settings::read(&params)?;
        let topics = [
            "deviceState",
            "carState",
            "controlsState",
            "radarState",
            "longitudinalPlan",
            "modelV2",
            "selfdriveState",
            "carControl",
            "navRouteNavd",
            gps,
            "navInstruction",
            "carrotNavi",
        ];
        let state = State::new(&topics, Options::default())?;
        Ok(Self {
            _temp_dir: temp_dir,
            state,
            owner: Owner::new(settings),
            vision: VisionCurveSpeed::default(),
            gps,
            onroad,
            curve_factor,
            curve_response,
            last_tick_ns: 0,
        })
    }

    fn accepts_topic(&self, topic: &'static str) -> bool {
        match topic {
            "gpsLocationExternal" | "gpsLocation" => topic == self.gps,
            _ => true,
        }
    }

    fn tick(
        &mut self,
        mono_ns: u64,
        pending: &mut BTreeMap<&'static str, Vec<u8>>,
        geos: Option<&Geos>,
    ) -> Result<ReplayRow, Box<dyn std::error::Error>> {
        let tick_ns = mono_ns.max(self.last_tick_ns.saturating_add(1_000));
        self.last_tick_ns = tick_ns;
        let mono = tick_ns as f64 * 1e-9;

        let batch: Vec<Vec<u8>> = std::mem::take(pending).into_values().collect();
        self.state.update(mono, &batch)?;

        let mut inputs = bus::read(&self.state, self.gps)?;
        if let Some(payload) = inputs.v2.take() {
            self.owner.navigation.accept_v2(payload, mono);
        } else if !inputs.v2_alive {
            self.owner.navigation.v2_transport_lost(mono);
        }

        let odometer = inputs.selfdrive_alive.then_some(inputs.distance_traveled);
        let projected = self
            .owner
            .navigation
            .select(mono, odometer)
            .map_err(Error::Contract)?;
        let v2_motorway = self.owner.navigation.navi_motorway(
            &projected,
            inputs.v2_alive,
            inputs.v2_recv_time,
            mono,
        );
        let guide = self
            .owner
            .navigation
            .lane_for(&projected, mono)
            .and_then(|lane| {
                LaneGuide::from_tmap(
                    lane.visible,
                    lane.count,
                    lane.current_lane,
                    lane.distance_m,
                    &lane.available,
                )
            });
        let _action = self.owner.serv.project(projected);
        self.owner.serv.nav.lane_guide = guide;

        let onroad = self.onroad;
        let route_update = self.owner.serv.projected.as_ref().and_then(|p| {
            let snapshot = p.selection.snapshot.as_ref()?;
            let control = &snapshot.control;
            if snapshot.source == Source::TmapLegacy
                && !control.route_present
                && !control.off_route
            {
                return None;
            }
            Some(RouteRef {
                session_id: &p.session_id,
                sequence: i64::try_from(p.sequences[4]).unwrap_or(i64::MAX),
                points: if control.route_present && !control.off_route {
                    &control.route_points
                } else {
                    &[]
                },
                onroad,
            })
        });
        let legacy_session = wire::external_route_connected(&self.owner.serv)
            .then_some(self.owner.serv.session_id.as_str());
        let vehicle_navi_active = self.owner.serv.vehicle_navi_tbt_active
            || self.owner.serv.vehicle_navi_guidance.is_some();
        let _changed = self.owner.route.select_live(
            inputs.navd_route.take(),
            legacy_session,
            route_update,
            vehicle_navi_active,
        );

        let curve = if inputs.model_usable {
            inputs.car.as_ref().and_then(|car| {
                curve_speed(
                    &inputs.model,
                    CurveInput {
                        v_ego: car.v_ego,
                        sensitivity: self.curve_factor,
                        lower_limit_kph: self.owner.serv.curve_floor(mono),
                        speed_ratio: car.v_clu_ratio,
                        a_ego: car.a_ego,
                        response_time: self.curve_response,
                    },
                )
            })
        } else {
            None
        };
        let vturn = self.vision.update_nanos(
            curve,
            mono,
            inputs.model_usable.then_some(inputs.model_stamp),
        );

        let preview = self.owner.route.preview(
            RouteInput {
                onroad,
                active_carrot: self.owner.serv.nav.active_carrot,
                position: (self.owner.serv.gps.longitude, self.owner.serv.gps.latitude),
                heading_deg: self.owner.serv.gps.bearing,
                road_limit: self.owner.serv.nav.road_limit,
                map_turn_factor: self.owner.serv.settings.map_turn_factor,
                curve_floor: self.owner.serv.curve_floor(mono),
                deceleration: self.owner.serv.settings.deceleration,
                v_ego: inputs.car.as_ref().map_or(0., |c| c.v_ego),
            },
            geos,
        )?;
        let mut paths = String::with_capacity(preview.points.len() * 24);
        for (p, d) in preview.points.iter().zip(&preview.distances) {
            if !paths.is_empty() {
                paths.push(';');
            }
            let _ = write!(paths, "{:.2},{:.2},{d:.2}", p.0, p.1);
        }

        if !self.owner.route.active
            || !self.owner.serv.settings.atc_merge
            || self.owner.serv.off_route
        {
            self.owner.serv.merge = Default::default();
            self.owner.serv.nav.merge_ahead = None;
        }

        self.owner
        .serv
        .gentle_turn
        .observe(&inputs.model, inputs.model_usable, inputs.model_stamp);
        let mut decision = self.owner.serv.tick(TickInput {
            now: mono,
            car: inputs.car.clone(),
            selfdrive_alive: inputs.selfdrive_alive,
            distance_traveled: inputs.distance_traveled,
            vision_speed: vturn,
            route_speed: preview.speed,
            gps: inputs.gps.clone(),
            nav_instruction: inputs.instruction.take(),
            lane_change_wait: inputs.lane_change_wait,
            long_active_at: inputs.long_active_at,
            v2_motorway,
        });
        if !decision.vehicle_navi_atc_active {
            if let Some(projected) = self.owner.serv.projected.as_ref() {
                let (lane_count, lane_mask) = self.owner.navigation.atc_recommended_lanes(
                    projected,
                    inputs.v2_alive,
                    inputs.v2_recv_time,
                    mono,
                    self.owner.serv.nav.turn_type,
                    self.owner.serv.nav.turn_info,
                    self.owner.serv.nav.x_turn_distance,
                );
                decision.atc_lane_count = lane_count;
                decision.atc_recommended_lane_mask = lane_mask;
            }
        }

        let wire_bytes = wire::carrot(&self.owner.serv, &decision, "", mono_ns, &paths)?;
        let msg = serialize::read_message(wire_bytes.as_slice(), ReaderOptions::new())?;
        let event::CarrotMan(cm) = msg.get_root::<event::Reader<'_>>()?.which()? else {
            return Err("unexpected wire output from carrot-man".into());
        };
        let cm = cm?;
        let mut candidates = Vec::new();
        for item in cm.get_deceleration_candidates()?.iter() {
            candidates.push(CandidateRow {
                source: item.get_source()?.to_str()?.to_owned(),
                speed_kph: item.get_speed_kph(),
                target_kph: item.get_target_kph(),
                distance_m: item.get_distance_m(),
            });
        }
        Ok(ReplayRow {
            mono_ns,
            active_carrot: cm.get_active_carrot(),
            n_road_limit_speed: cm.get_n_road_limit_speed(),
            v_turn_speed: cm.get_v_turn_speed(),
            x_turn_info: cm.get_x_turn_info(),
            x_dist_to_turn: cm.get_x_dist_to_turn(),
            x_spd_type: cm.get_x_spd_type(),
            x_spd_limit: cm.get_x_spd_limit(),
            x_spd_dist: cm.get_x_spd_dist(),
            atc_type: cm.get_atc_type()?.to_str()?.to_owned(),
            vehicle_navi_atc_active: cm.get_vehicle_navi_atc_active(),
            atc_state: self.owner.serv.speed.atc_activate_count,
            desired_speed: cm.get_desired_speed(),
            desired_source: cm.get_desired_source()?.to_str()?.to_owned(),
            v_cruise_target: decision.desired_speed,
            route_speed: decision.route_speed,
            external_route_active: cm.get_external_route_active(),
            vehicle_navi_active: cm.get_vehicle_navi_active(),
            vehicle_navi_speed: cm.get_vehicle_navi_speed(),
            vehicle_navi_section_active: cm.get_vehicle_navi_section_active(),
            vehicle_navi_available: cm.get_vehicle_navi_available(),
            vehicle_navi_curve_current_speed: cm.get_vehicle_navi_curve_current_speed(),
            vehicle_navi_curve_is_ramp: cm.get_vehicle_navi_curve_is_ramp(),
            vehicle_navi_junction_type: cm.get_vehicle_navi_junction_type(),
            vehicle_navi_junction_side: cm.get_vehicle_navi_junction_side(),
            vehicle_navi_junction_distance: cm.get_vehicle_navi_junction_distance(),
            position_source: cm.get_position_source()?.to_str()?.to_owned(),
            x_pos_lat: cm.get_x_pos_lat(),
            x_pos_lon: cm.get_x_pos_lon(),
            x_pos_angle: cm.get_x_pos_angle(),
            x_pos_speed: cm.get_x_pos_speed(),
            traffic_state: cm.get_traffic_state(),
            decel_provider: cm.get_decel_provider()?.to_str()?.to_owned(),
            deceleration_candidates_count: candidates.len(),
            deceleration_candidates: candidates,
        })
    }
}

fn subscribed_topic(which: &event::WhichReader<'_>) -> Option<&'static str> {
    match which {
        event::DeviceState(_) => Some("deviceState"),
        event::CarState(_) => Some("carState"),
        event::ControlsState(_) => Some("controlsState"),
        event::RadarState(_) => Some("radarState"),
        event::LongitudinalPlan(_) => Some("longitudinalPlan"),
        event::ModelV2(_) => Some("modelV2"),
        event::SelfdriveState(_) => Some("selfdriveState"),
        event::CarControl(_) => Some("carControl"),
        event::NavRouteNavd(_) => Some("navRouteNavd"),
        event::GpsLocationExternal(_) => Some("gpsLocationExternal"),
        event::GpsLocation(_) => Some("gpsLocation"),
        event::NavInstruction(_) => Some("navInstruction"),
        event::CarrotNavi(_) => Some("carrotNavi"),
        _ => None,
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut geos_path = env::var_os("CARROT_GEOS_LIBRARY").map(PathBuf::from);
    let mut cadence = Cadence::CarrotMan;
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--help" | "-h" => {
                eprintln!(
                    "usage: ssikssik_carrot_man_replay [--geos PATH] [--cadence carrot|model]"
                );
                return Ok(());
            }
            "--geos" => {
                geos_path = Some(PathBuf::from(
                    args.next().ok_or("missing path after --geos")?,
                ));
            }
            "--cadence" => {
                cadence = match args.next().as_deref() {
                    Some("carrot") => Cadence::CarrotMan,
                    Some("model") => Cadence::ModelV2,
                    _ => return Err("expected --cadence carrot|model".into()),
                };
            }
            other => return Err(format!("unknown argument: {other}").into()),
        }
    }

    let geos = geos_path.as_deref().map(Geos::open).transpose()?;

    let mut reader = RecordingReader {
        inner: BufReader::with_capacity(256 * 1024, io::stdin().lock()),
        buf: Vec::with_capacity(64 * 1024),
    };
    let mut out = BufWriter::new(io::stdout().lock());
    let reader_opts = ReaderOptions {
        traversal_limit_in_words: Some(64 * 1024 * 1024),
        nesting_limit: 64,
    };

    let mut runtime: Option<ReplayRuntime> = None;
    let mut pending: BTreeMap<&'static str, Vec<u8>> = BTreeMap::new();

    loop {
        reader.buf.clear();
        let Some(message) = serialize::try_read_message(&mut reader, reader_opts)? else {
            break;
        };
        let ev = message.get_root::<event::Reader<'_>>()?;
        let mono_ns = ev.get_log_mono_time();
        let Ok(which) = ev.which() else {
            continue;
        };

        if let event::InitData(init) = which {
            if runtime.is_none() {
                let rt = ReplayRuntime::from_init(init?)?;
                pending.retain(|topic, _| rt.accepts_topic(topic));
                runtime = Some(rt);
            }
            continue;
        }

        let is_trigger = match (&which, cadence) {
            (event::CarrotMan(_), Cadence::CarrotMan) => true,
            (event::ModelV2(_), Cadence::ModelV2) => true,
            _ => false,
        };

        if let Some(topic) = subscribed_topic(&which) {
            let accept = runtime
                .as_ref()
                .is_none_or(|rt| rt.accepts_topic(topic));
            if accept {
                pending.insert(topic, reader.buf.clone());
            }
        }

        if is_trigger {
            if let Some(rt) = runtime.as_mut() {
                let row = rt.tick(mono_ns, &mut pending, geos.as_ref())?;
                serde_json::to_writer(&mut out, &row)?;
                out.write_all(b"\n")?;
            }
        }
    }

    out.flush()?;
    Ok(())
}
