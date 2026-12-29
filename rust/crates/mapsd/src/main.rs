//! openpilot-mapsd: carrot's `selfdrive/navigation/mapsd.py`. Renders the
//! N16 route map while something wants it (an eGPU, a navigation graph, the
//! cluster HUD's nav-model view, a Carrot Web page) and a route, a position
//! and a fresh instruction exist; black otherwise. The image also goes to a
//! small PNG preview with the reason for what it shows.
use openpilot_cereal::{car_capnp::car_state, custom_capnp::carrot_man, log_capnp::event};
use openpilot_logging::{
    log_site,
    producer::{Factory, Logger},
    record::Record,
    Fields, Value,
};
use openpilot_mapsd::{
    display,
    output::{self, Map, DEMAND_PATH, MAP_BYTES},
    preview,
    remote::{Archive, Mapbox},
    renderer::{MapRenderer, Position},
    route::{car_pose, RouteSelection, RouteTracker, MAX_ROUTE_POINTS},
    tiles::{retry_delay, HybridTiles, Remote},
    vehicle_navi_route::{
        next_render_interval, ramp_status_path, stock_area_requested, stock_navi_map_active,
        stock_notice_probe_active, turn_status_path, write_ramp_status, write_turn_probe, Maneuver,
        NavInstruction, RampStatus, StockNaviInput, TurnStatus, VehicleNaviRouteSynthesizer,
        TURN_PROBE_INTERVAL_S,
    },
    Error,
};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::{Options, State},
};
use openpilot_navd::position::{CarPark, CarrotFix, GpsFix, ParkedPosition, Sample};
use std::{
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

fn monotonic() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}

fn cpu_time() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::ProcessCPUTime);
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}

fn heading(mode: &str) -> (bool, bool) {
    match mode {
        "0" => (false, false),
        "1" => (true, false),
        _ => (true, true), // mode 2, including a missing or malformed setting
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Render {
    Wait,
    Blank,
    Draw,
}

fn render_action(
    now: f64,
    next_render: f64,
    retry_at: f64,
    was_ready: bool,
    ready: bool,
) -> Render {
    // As in mapsd.py, loss and recovery both bypass the frame interval.
    // A recovered GPS fix or instruction must not bypass tile retry backoff.
    if now < next_render && was_ready == ready {
        Render::Wait
    } else if ready && now >= retry_at {
        Render::Draw
    } else {
        Render::Blank
    }
}

fn should_write_map(wanted: bool, ready: bool, action: Render) -> bool {
    wanted || ready || matches!(action, Render::Blank)
}

const INITIAL_IDLE_PREVIEW_PENDING: bool = true;

fn should_write_preview(
    wanted: bool,
    idle_preview_pending: bool,
    finished: f64,
    next_preview: f64,
) -> bool {
    (wanted && finished >= next_preview) || (!wanted && idle_preview_pending)
}

enum Source {
    Mapbox(Mapbox),
    Archive(Archive),
}
impl Remote for Source {
    fn version(&mut self) -> Result<Option<String>, Error> {
        match self {
            Self::Mapbox(r) => r.version(),
            Self::Archive(r) => r.version(),
        }
    }
    fn fetch(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error> {
        match self {
            Self::Mapbox(r) => r.fetch(z, x, y),
            Self::Archive(r) => r.fetch(z, x, y),
        }
    }
}

/// Why the route map was or was not drawn, summarised every 30 s while
/// something wants the map: a `mapsdStatus` event in the rlog and a line on
/// the console. Without it a drive cannot tell a black map from a real one.
#[derive(Default)]
struct Status {
    since: f64,
    counts: Vec<(&'static str, i128)>,
}

impl Status {
    const INTERVAL: f64 = 30.;

    fn count(&mut self, reason: &'static str, tiles: &str, now: f64, logger: Option<&mut Logger>) {
        if self.counts.is_empty() {
            self.since = now;
        }
        match self.counts.iter_mut().find(|(name, _)| *name == reason) {
            Some((_, n)) => *n += 1,
            None => self.counts.push((reason, 1)),
        }
        if now - self.since < Self::INTERVAL {
            return;
        }
        let summary: Vec<String> = self
            .counts
            .iter()
            .map(|(name, n)| format!("{name}={n}"))
            .collect();
        eprintln!(
            "mapsd: maps in the last {:.0} s (tiles from {tiles}): {}",
            now - self.since,
            summary.join(" ")
        );
        if let Some(logger) = logger {
            let mut fields = Fields::default();
            for (name, n) in &self.counts {
                fields.insert((*name).to_owned(), Value::Integer(*n));
            }
            fields.insert("seconds".to_owned(), Value::Float(now - self.since));
            fields.insert("tiles".to_owned(), Value::Text(tiles.to_owned()));
            // Evidence only: a logging failure must not stop the map.
            if let Ok(record) = Record::event("mapsdStatus", Vec::new(), fields) {
                let _ = logger.emit(log_site!(), record);
            }
        }
        self.counts.clear();
    }
}

fn text(params: &openpilot_params::Params, key: &str) -> String {
    params
        .get(key)
        .ok()
        .flatten()
        .map(|v| String::from_utf8_lossy(&v).trim().to_owned())
        .unwrap_or_default()
}

fn mapbox_token(params: &openpilot_params::Params) -> String {
    std::env::var("MAPBOX_TOKEN")
        .ok()
        .map(|t| t.trim().to_owned())
        .filter(|t| !t.is_empty())
        .unwrap_or_else(|| text(params, "MapboxPublicKey"))
}

// Compare the token itself, not just its length, but only log the source kind.
#[derive(PartialEq)]
enum TileConfig {
    Mapbox(String),
    Archive(String),
    Offline,
}

impl TileConfig {
    fn read(params: &openpilot_params::Params) -> Self {
        let token = mapbox_token(params);
        if !token.is_empty() {
            return Self::Mapbox(token);
        }
        let url = text(params, "MapTilesUrl");
        if url.starts_with("https://") || url.starts_with("http://") {
            Self::Archive(url)
        } else {
            Self::Offline
        }
    }

    fn connect(&self) -> Option<Source> {
        match self {
            Self::Mapbox(token) => Some(Source::Mapbox(Mapbox::new(token.clone()))),
            Self::Archive(url) => Some(Source::Archive(Archive::new(url.clone()))),
            Self::Offline => None,
        }
    }

    fn label(&self) -> &'static str {
        match self {
            Self::Mapbox(_) => "mapbox",
            Self::Archive(_) => "url",
            Self::Offline => "none",
        }
    }
}

fn store_root() -> PathBuf {
    if Path::new("/TICI").exists() {
        PathBuf::from("/data/navigation/tiles")
    } else {
        PathBuf::from(std::env::var("HOME").unwrap_or_default()).join(".comma/navigation/tiles")
    }
}

/// What the shared parked-position fusion (`openpilot_navd::position`) reads,
/// as mapsd.py's SubMaster gives it.
fn sample(sub: &SubMaster, now: f64) -> Sample {
    let state = &sub.state;
    let mut sample = Sample {
        now,
        ..Sample::default()
    };
    if let Ok(topic) = state.topic("carrotMan") {
        if topic.seen {
            if let Some(event::Which::CarrotMan(Ok(c))) =
                topic.event().ok().and_then(|e| e.which().ok())
            {
                let c: carrot_man::Reader = c;
                sample.carrot = Some(CarrotFix {
                    valid: topic.valid,
                    received: topic.receive_time,
                    position_source_empty: c
                        .get_position_source()
                        .ok()
                        .and_then(|s| s.to_str().ok())
                        .unwrap_or("")
                        .is_empty(),
                    heading_valid: c.get_position_heading_valid(),
                    fix_mono_ns: c.get_position_fix_mono_time(),
                    position_mono_ns: c.get_position_mono_time(),
                    latitude: f64::from(c.get_x_pos_lat()),
                    longitude: f64::from(c.get_x_pos_lon()),
                    angle: f64::from(c.get_x_pos_angle()),
                    speed: f64::from(c.get_x_pos_speed()),
                });
            }
        }
    }
    for name in ["gpsLocation", "gpsLocationExternal"] {
        let Ok(topic) = state.topic(name) else {
            continue;
        };
        if !topic.seen {
            continue;
        }
        let Ok(e) = topic.event() else { continue };
        let gps = match e.which() {
            Ok(event::Which::GpsLocation(Ok(g))) | Ok(event::Which::GpsLocationExternal(Ok(g))) => {
                g
            }
            _ => continue,
        };
        sample.gps.push(GpsFix {
            valid: topic.valid,
            has_fix: gps.get_has_fix(),
            received: topic.receive_time,
            log_mono_time: topic.log_mono_time,
            latitude: gps.get_latitude(),
            longitude: gps.get_longitude(),
            bearing: f64::from(gps.get_bearing_deg()),
            speed: f64::from(gps.get_speed()),
        });
    }
    if let Ok(topic) = state.topic("carState") {
        if topic.seen {
            if let Some(event::Which::CarState(Ok(car))) =
                topic.event().ok().and_then(|e| e.which().ok())
            {
                sample.car = Some(CarPark {
                    valid: topic.valid,
                    alive: topic.alive,
                    received: topic.receive_time,
                    park: car.get_gear_shifter() == Ok(car_state::GearShifter::Park),
                    standstill: car.get_standstill(),
                    v_ego: f64::from(car.get_v_ego()),
                });
            }
        }
    }
    sample
}

/// mapsd.py's demand & display flags, checked once a second: an eGPU, a
/// Jetlink/driving nav graph (DEMAND_PATH), the cluster HUD's nav-model view,
/// or a web page. Returns `(wanted, display)`.
fn demand_flags(params: &openpilot_params::Params) -> (bool, bool) {
    let display = text(params, "ClusterHudScreenMode") == "7"
        || preview::fresh(Path::new(preview::WEB_DEMAND_PATH));
    let model = std::fs::metadata(DEMAND_PATH)
        .and_then(|m| m.modified())
        .ok()
        .and_then(|m| std::time::SystemTime::now().duration_since(m).ok())
        .is_some_and(|age| age < Duration::from_secs(3));
    let wanted = display || params.get_bool("UsbGpuActive").unwrap_or(false) || model;
    (wanted, display)
}

fn stock_navi_input(state: &State) -> StockNaviInput {
    let mut input = StockNaviInput::default();
    if let Ok(topic) = state.topic("carrotNavi") {
        if topic.seen && topic.alive && topic.valid {
            if let Some(event::Which::CarrotNavi(Ok(navi))) =
                topic.event().ok().and_then(|e| e.which().ok())
            {
                input.carrot_navi_connected = navi.get_connected();
            }
        }
    }
    if let Ok(topic) = state.topic("carrotMan") {
        if topic.seen {
            input.carrot_man_valid = topic.valid;
            input.carrot_man_recv_time = topic.receive_time;
            if let Some(event::Which::CarrotMan(Ok(cm))) =
                topic.event().ok().and_then(|e| e.which().ok())
            {
                input.vehicle_navi_available = cm.get_vehicle_navi_available();
                input.x_turn_info = cm.get_x_turn_info();
                input.n_go_pos_dist = cm.get_n_go_pos_dist();
                input.n_go_pos_time = cm.get_n_go_pos_time();
                input.external_route_active = Some(cm.get_external_route_active());
                input.remote = cm
                    .get_remote()
                    .ok()
                    .and_then(|s| s.to_str().ok())
                    .unwrap_or("")
                    .to_owned();
                input.active_carrot = cm.get_active_carrot();
            }
        }
    }
    if let Ok(topic) = state.topic("carState") {
        if topic.seen {
            input.car_state_valid = topic.valid;
            input.car_state_recv_time = topic.receive_time;
            if let Some(event::Which::CarState(Ok(cs))) =
                topic.event().ok().and_then(|e| e.which().ok())
            {
                input.can_valid = cs.get_can_valid();
                input.can_timeout = cs.get_can_timeout();
                input.turn_distance_unconfirmed = cs.get_vehicle_navi_turn_distance_unconfirmed();
                input.turn_notice_speed_valid = cs.get_vehicle_navi_turn_notice_speed_valid();
                input.vehicle_navi_turn_info = cs.get_vehicle_navi_turn_info();
                input.vehicle_navi_turn_source = cs.get_vehicle_navi_turn_source();
                input.vehicle_navi_turn_display_type = cs.get_vehicle_navi_turn_display_type();
            }
        }
    }
    input
}

fn read_nav_instruction(state: &State) -> Option<NavInstruction> {
    let topic = state.topic("navInstructionCarrot").ok()?;
    if !topic.seen || !topic.valid {
        return None;
    }
    let event::Which::NavInstructionCarrot(Ok(inst)) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    let maneuver_type = inst
        .get_maneuver_type()
        .ok()
        .and_then(|s| s.to_str().ok())
        .unwrap_or("")
        .to_owned();
    let maneuver_modifier = inst
        .get_maneuver_modifier()
        .ok()
        .and_then(|s| s.to_str().ok())
        .unwrap_or("")
        .to_owned();
    let maneuver_distance = f64::from(inst.get_maneuver_distance());
    let mut all_maneuvers = Vec::new();
    if let Ok(list) = inst.get_all_maneuvers() {
        all_maneuvers.reserve(list.len() as usize);
        for m in list.iter() {
            all_maneuvers.push(Maneuver {
                maneuver_type: m
                    .get_type()
                    .ok()
                    .and_then(|s| s.to_str().ok())
                    .unwrap_or("")
                    .to_owned(),
                modifier: m
                    .get_modifier()
                    .ok()
                    .and_then(|s| s.to_str().ok())
                    .unwrap_or("")
                    .to_owned(),
                distance: f64::from(m.get_distance()),
            });
        }
    }
    Some(NavInstruction {
        maneuver_type,
        maneuver_modifier,
        maneuver_distance,
        all_maneuvers,
    })
}

fn build_nav_missing_branch(
    route_id: u64,
    map_mono_time: u64,
    turn_info: u8,
    log_mono_time: u64,
) -> Vec<u8> {
    let mut msg = capnp::message::Builder::new_default();
    let mut ev = msg.init_root::<event::Builder<'_>>();
    ev.set_valid(true);
    ev.set_log_mono_time(log_mono_time);
    let mut branch = ev.init_nav_missing_branch();
    branch.set_route_id(route_id);
    branch.set_map_mono_time(map_mono_time);
    branch.set_turn_info(turn_info);
    capnp::serialize::write_message_to_words(&msg)
}

#[allow(clippy::too_many_arguments)]
fn handle_tile_error(
    error: &Error,
    label: &str,
    config: &TileConfig,
    failures: &mut u32,
    renderer: &mut MapRenderer,
    tiles: &mut HybridTiles<Source>,
    synthesizer: &mut VehicleNaviRouteSynthesizer,
    retry_at: &mut f64,
) {
    *failures = failures.saturating_add(1);
    let delay = retry_delay(*failures);
    if *failures >= 5 || matches!(error, Error::Format(_)) {
        *renderer = MapRenderer::default();
        if let Ok(new_tiles) =
            HybridTiles::new(&store_root(), config.connect(), Box::new(monotonic))
        {
            *tiles = new_tiles;
        }
        synthesizer.reset();
    }
    eprintln!("mapsd: {label}; retry in {delay} seconds: {error}");
    *retry_at = monotonic() + delay;
}

/// The map panel's downloads on their own thread (it inherits the little
/// cores and nice 15). The loop only says where the car is and which style
/// the panel wants; None stops the downloads.
type PanelTarget = Option<(display::Style, (f64, f64))>;

struct PanelTiles {
    /// (Mapbox token, target)
    shared: Arc<std::sync::Mutex<(String, PanelTarget)>>,
}

impl PanelTiles {
    fn start(stop: Arc<AtomicBool>) -> std::io::Result<Self> {
        let shared = Arc::new(std::sync::Mutex::new((String::new(), None)));
        let worker = Arc::clone(&shared);
        std::thread::Builder::new()
            .name("mapsd-panel".into())
            .spawn(move || {
                let mut fetcher = display::Fetcher::new(String::new(), display::store_root());
                while !stop.load(Ordering::Relaxed) {
                    let (token, target) = match worker.lock() {
                        Ok(state) => state.clone(),
                        Err(_) => return,
                    };
                    if token != fetcher.token() {
                        fetcher = display::Fetcher::new(token, display::store_root());
                    }
                    let fetched = target.is_some_and(|(style, (longitude, latitude))| {
                        fetcher.step(style, longitude, latitude, monotonic())
                    });
                    // Back to back while tiles are missing, else 5 checks a second.
                    if !fetched {
                        std::thread::sleep(Duration::from_millis(200));
                    }
                }
            })?;
        Ok(Self { shared })
    }

    fn set_token(&self, config: &TileConfig) {
        if let Ok(mut state) = self.shared.lock() {
            match config {
                TileConfig::Mapbox(token) => state.0.clone_from(token),
                _ => state.0.clear(),
            }
        }
    }

    fn aim(&self, target: PanelTarget) {
        if let Ok(mut state) = self.shared.lock() {
            state.1 = target;
        }
    }
}

/// Auxiliary work shares only the little cores, at normal priority: never
/// compete with camera, control, radar, driving model or DM on cores 4..7.
fn little_cores() {
    let mut set = rustix::thread::CpuSet::new();
    for core in 0..4 {
        set.set(core);
    }
    if let Err(error) = rustix::thread::sched_setaffinity(None, &set) {
        eprintln!("mapsd: little-core affinity: {error}");
    }
    let _ = rustix::process::nice(15);
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let stop = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGTERM, signal_hook::consts::SIGINT] {
        signal_hook::flag::register(signal, Arc::clone(&stop))?;
    }
    little_cores();
    let params = openpilot_params::Params::for_runtime()?;
    let mut sub = SubMaster::for_runtime(
        &[
            "carrotMan",
            "carrotNavi",
            "gpsLocation",
            "gpsLocationExternal",
            "navRoute",
            "navInstructionCarrot",
            "carState",
        ],
        Options::default(),
    )?;
    let mut pub_master = PubMaster::for_runtime(&["navMissingBranch"])?;
    let mut renderer = MapRenderer::default();
    let mut config = TileConfig::read(&params);
    let clock: Box<dyn FnMut() -> f64 + Send> = Box::new(monotonic);
    let mut tiles = HybridTiles::new(&store_root(), config.connect(), clock)?;
    let mut failures = 0u32;
    let mut area_failures = 0u32;
    let mut area_retry_at = 0f64;
    let mut coordinates = Vec::new();
    let mut route_id = 0u64;
    let mut selection = RouteSelection::default();
    let mut status = Status::default();
    let mut logger = Factory::for_runtime().ok().map(|factory| factory.logger());
    let mut tracker: Option<RouteTracker> = None;
    let mut synthesizer = VehicleNaviRouteSynthesizer::new();
    let mut position = ParkedPosition::default();
    let panel = PanelTiles::start(Arc::clone(&stop))?;
    panel.set_token(&config);
    let mut panel_style: Option<display::Style> = None;
    let (mut route_generation, mut panel_route) = (0u64, None::<u64>);
    let (mut next_render, mut next_config, mut was_ready) = (0f64, 0f64, false);
    let (mut demand_checked, mut wanted, mut display, mut retry_at, mut next_preview) =
        (0f64, false, false, 0f64, 0f64);
    let mut idle_preview_pending = INITIAL_IDLE_PREVIEW_PENDING;
    let mut next_turn_probe = 0f64;
    let (mut vehicle_navi_route_drive, mut experimental) = (false, false);
    let (mut car_heading, mut route_align) = (true, false);
    let mut last_turn_status: Option<(Option<TurnStatus>, u8)> = None;
    let mut turn_write_retry_at = 0f64;
    let mut last_ramp_status: Option<RampStatus> = None;
    let turn_path = turn_status_path();
    let ramp_path = ramp_status_path();
    let out = Path::new(output::PATH);
    let preview_dir = Path::new(preview::PREVIEW_PATH)
        .parent()
        .unwrap_or(Path::new("/dev/shm"));
    while !stop.load(Ordering::Relaxed) {
        sub.update(Duration::from_millis(100))?;
        let now = monotonic();
        if now >= next_config {
            next_config = now + 5.;
            let current = TileConfig::read(&params);
            if current != config {
                config = current;
                panel.set_token(&config);
                let clock: Box<dyn FnMut() -> f64 + Send> = Box::new(monotonic);
                tiles = HybridTiles::new(&store_root(), config.connect(), clock)?;
                // Decoded roads and cached gaps belong to the previous source.
                renderer = MapRenderer::default();
                synthesizer.reset();
                failures = 0;
                area_failures = 0;
                area_retry_at = 0.;
                retry_at = 0.;
                next_render = 0.;
            }
        }
        if let Ok(topic) = sub.state.topic("navRoute") {
            if topic.updated {
                if let Some(event::Which::NavRoute(Ok(r))) =
                    topic.event().ok().and_then(|e| e.which().ok())
                {
                    coordinates.clear();
                    if topic.valid {
                        if let Ok(points) = r.get_coordinates() {
                            // Keep one extra point to distinguish oversize from exactly full.
                            let points = points.iter().take(MAX_ROUTE_POINTS + 1);
                            coordinates.extend(points.map(|p| {
                                [f64::from(p.get_longitude()), f64::from(p.get_latitude())]
                            }));
                        }
                    }
                    if let Some((id, selected)) =
                        selection.update(r.get_carrot_route_id(), &coordinates)
                    {
                        route_id = id;
                        route_generation += 1;
                        tracker = RouteTracker::new(selected);
                        synthesizer.reset();
                        next_render = 0.;
                    }
                }
            }
        }
        let fix = position.update(&sample(&sub, now), 0.5);
        let instruction = sub
            .state
            .topic("navInstructionCarrot")
            .ok()
            .is_some_and(|t| instruction_fresh(t, now));
        if now >= demand_checked {
            let was_wanted = wanted;
            (wanted, display) = demand_flags(&params);
            if was_wanted && !wanted {
                idle_preview_pending = true;
            } else if wanted {
                idle_preview_pending = false;
            }
            let mode = text(&params, "MapCarHeading");
            (car_heading, route_align) = heading(&mode);
            vehicle_navi_route_drive = params.get_bool("VehicleNaviRouteDrive").unwrap_or(false);
            experimental = vehicle_navi_route_drive && text(&params, "NavModelCommand") == "2";
            demand_checked = now + 1.;
            panel_style = display::read_demand(Path::new(display::DEMAND_PATH));
        }
        // The onroad map panel: its route when that changed; its tiles come
        // from PanelTiles' own thread, so a slow download never delays the
        // model's map.
        if panel_style.is_some() {
            if panel_route != Some(route_generation) {
                let route = tracker.as_ref().map_or(&[][..], RouteTracker::route);
                match display::write_route(Path::new(display::ROUTE_PATH), route) {
                    Ok(()) => panel_route = Some(route_generation),
                    Err(error) => eprintln!("mapsd: write panel route: {error}"),
                }
            }
        } else {
            panel_route = None;
        }
        panel.aim(panel_style.zip(fix.as_ref().map(|f| (f.longitude, f.latitude))));
        let stock_input = stock_navi_input(&sub.state);
        let stock_navi_mode = stock_navi_map_active(
            &stock_input,
            route_id,
            tracker.is_some(),
            instruction,
            vehicle_navi_route_drive,
        );
        let area = stock_area_requested(
            &stock_input,
            now,
            tracker.is_some(),
            vehicle_navi_route_drive,
            display,
            stock_navi_mode,
        );
        let probe = stock_navi_mode
            || stock_notice_probe_active(
                &stock_input,
                route_id,
                tracker.is_some(),
                instruction,
                vehicle_navi_route_drive,
            );
        if !probe {
            synthesizer.reset();
        }
        let ready =
            wanted && (tracker.is_some() || stock_navi_mode) && fix.is_some() && instruction;
        if probe && !ready && fix.is_some() && now >= next_turn_probe && now >= retry_at {
            next_turn_probe = now + TURN_PROBE_INTERVAL_S;
            let nav_inst = read_nav_instruction(&sub.state);
            if let Err(error) = synthesizer.synthesize_with_renderer(
                fix.as_ref(),
                nav_inst.as_ref(),
                &mut renderer,
                &mut tiles,
                now,
            ) {
                handle_tile_error(
                    &error,
                    "turn probe map unavailable",
                    &config,
                    &mut failures,
                    &mut renderer,
                    &mut tiles,
                    &mut synthesizer,
                    &mut retry_at,
                );
            }
        }
        let action = render_action(now, next_render, retry_at, was_ready, ready);
        was_ready = ready;
        if action != Render::Wait {
            let started = monotonic();
            let cpu_started = cpu_time();
            let mut map = Map {
                route_id,
                rendered_ns: (started * 1e9) as u64,
                valid: false,
                image: Vec::new(),
            };
            let mut missing_branch = 0u8;
            let mut reason = if !wanted {
                "idle"
            } else if tracker.is_none() && !stock_navi_mode {
                "route"
            } else if fix.is_none() {
                "position"
            } else if !instruction {
                "instruction"
            } else {
                "tiles"
            };
            if action == Render::Draw {
                let fix = fix.expect("ready");
                if let Some(tracker) = tracker.as_mut() {
                    let advance = fix.speed * (now - fix.time).max(0.);
                    match tracker.update_pose(fix.longitude, fix.latitude, advance, 50.) {
                        Some(pose) => {
                            let (lon, lat, bearing) = if car_heading {
                                car_pose(
                                    pose,
                                    fix.longitude,
                                    fix.latitude,
                                    fix.bearing,
                                    fix.speed,
                                    advance,
                                )
                            } else {
                                pose
                            };
                            let aligned = route_align
                                .then(|| tracker.aligned_window(tracker.center(), bearing));
                            match renderer.render(
                                &mut tiles,
                                Position {
                                    latitude: lat,
                                    longitude: lon,
                                    bearing,
                                },
                                Some(aligned.as_deref().unwrap_or_else(|| tracker.route())),
                            ) {
                                Ok(result) if result.valid() => {
                                    failures = 0;
                                    map.valid = true;
                                    map.image = result.image;
                                    reason = "ready";
                                }
                                Ok(_) => reason = "tiles",
                                Err(error) => {
                                    handle_tile_error(
                                        &error,
                                        "map unavailable",
                                        &config,
                                        &mut failures,
                                        &mut renderer,
                                        &mut tiles,
                                        &mut synthesizer,
                                        &mut retry_at,
                                    );
                                }
                            }
                        }
                        None => reason = "route_position",
                    }
                } else {
                    let nav_inst = read_nav_instruction(&sub.state);
                    match synthesizer.synthesize_with_renderer(
                        Some(&fix),
                        nav_inst.as_ref(),
                        &mut renderer,
                        &mut tiles,
                        started,
                    ) {
                        Ok(Some((render_route, (lon, lat, bearing)))) => {
                            match renderer.render(
                                &mut tiles,
                                Position {
                                    latitude: lat,
                                    longitude: lon,
                                    bearing,
                                },
                                Some(&render_route),
                            ) {
                                Ok(result) if result.valid() => {
                                    failures = 0;
                                    map.valid = true;
                                    map.image = result.image;
                                    reason = "ready";
                                }
                                Ok(_) => reason = "tiles",
                                Err(error) => {
                                    handle_tile_error(
                                        &error,
                                        "map unavailable",
                                        &config,
                                        &mut failures,
                                        &mut renderer,
                                        &mut tiles,
                                        &mut synthesizer,
                                        &mut retry_at,
                                    );
                                }
                            }
                        }
                        Ok(None) => {
                            missing_branch = synthesizer.missing_branch();
                            reason = if synthesizer.last_failure() == Some("tiles") {
                                "tiles"
                            } else {
                                "route_match"
                            };
                        }
                        Err(error) => {
                            handle_tile_error(
                                &error,
                                "map unavailable",
                                &config,
                                &mut failures,
                                &mut renderer,
                                &mut tiles,
                                &mut synthesizer,
                                &mut retry_at,
                            );
                        }
                    }
                }
            }
            if !map.valid {
                map.image.resize(MAP_BYTES, 0);
            }
            let finished = monotonic();
            let elapsed = finished - started;
            if elapsed >= 0.5 {
                map.valid = false;
                map.image.fill(0);
                reason = "slow";
            }
            let cpu = cpu_time() - cpu_started;
            let gap = missing_branch != 0 && reason == "route_match" && elapsed < 0.5;
            next_render = finished + next_render_interval(cpu, map.valid, gap, experimental);
            if wanted {
                status.count(reason, config.label(), finished, logger.as_mut());
            }
            if should_write_map(wanted, ready, action) {
                if let Err(error) = output::write(out, &map) {
                    eprintln!("mapsd: write map: {error}");
                }
            }
            if gap {
                let bytes = build_nav_missing_branch(
                    route_id,
                    map.rendered_ns,
                    missing_branch,
                    (finished * 1e9) as u64,
                );
                if let Err(error) = pub_master.send("navMissingBranch", &bytes) {
                    eprintln!("mapsd: send navMissingBranch: {error}");
                }
            }
            // The shared preview for Carrot Web and the cluster HUD, twice a
            // second while demanded, plus one initial/final "idle" preview on
            // startup or when demand drops so readers do not keep showing a
            // stale frame or status.
            if should_write_preview(wanted, idle_preview_pending, finished, next_preview) {
                let mut preview_img: Option<Vec<u8>> = None;
                let mut preview_status = reason;
                if area && matches!(reason, "route" | "route_match") {
                    if let Some(fix) = fix.as_ref() {
                        if finished < retry_at.max(area_retry_at) {
                            preview_status = "tiles";
                        } else {
                            let pos = Position {
                                latitude: fix.latitude,
                                longitude: fix.longitude,
                                bearing: fix.bearing,
                            };
                            match preview::area_preview(&mut renderer, &mut tiles, pos) {
                                Ok((img, status_str)) => {
                                    preview_img = img;
                                    preview_status = status_str;
                                    area_failures = 0;
                                }
                                Err(error) => {
                                    preview_status = "tiles";
                                    area_failures = area_failures.saturating_add(1);
                                    let delay = retry_delay(area_failures);
                                    area_retry_at = monotonic() + delay;
                                    eprintln!("mapsd: area preview unavailable: {error}");
                                }
                            }
                            if preview_img.is_some() && monotonic() - started >= 0.5 {
                                preview_img = None;
                                preview_status = "slow";
                            }
                        }
                    } else {
                        preview_status = "position";
                    }
                }
                let img_bytes = preview_img.as_deref().unwrap_or(&map.image);
                if let Err(error) = preview::write(img_bytes, 256, 256, preview_status, preview_dir)
                {
                    eprintln!("mapsd: write preview: {error}");
                }
                if !wanted {
                    idle_preview_pending = false;
                }
                next_preview = finished + 0.5;
            }
        }
        let turn_status = synthesizer.turn_probe(probe, fix.is_some(), now < retry_at);
        if last_turn_status.as_ref() != Some(&turn_status) && now >= turn_write_retry_at {
            match write_turn_probe(turn_status.0.as_ref(), turn_status.1, &turn_path) {
                Ok(()) => last_turn_status = Some(turn_status),
                Err(error) => {
                    eprintln!("mapsd: write turn status: {error}");
                    turn_write_retry_at = now + TURN_PROBE_INTERVAL_S;
                }
            }
        }
        let ramp_status = stock_navi_mode
            .then(|| synthesizer.ramp_status().cloned())
            .flatten();
        if ramp_status != last_ramp_status {
            if let Err(error) = write_ramp_status(ramp_status.as_ref(), &ramp_path) {
                eprintln!("mapsd: write ramp status: {error}");
            }
            last_ramp_status = ramp_status;
        }
    }
    Ok(())
}

fn instruction_fresh(topic: &openpilot_messaging::state::Topic, now: f64) -> bool {
    if !topic.seen
        || !topic.valid
        || topic.log_mono_time == 0
        || !now.is_finite()
        || !topic.receive_time.is_finite()
    {
        return false;
    }
    let published = topic.log_mono_time as f64 / 1e9;
    (0. ..2.).contains(&(now - topic.receive_time)) && (0. ..2.).contains(&(now - published))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delayed_or_future_instruction_is_not_fresh() {
        let make_inst = |log_mono_time: u64| {
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder<'_>>();
            ev.set_valid(true);
            ev.set_log_mono_time(log_mono_time);
            let _ = ev.init_nav_instruction_carrot();
            capnp::serialize::write_message_to_words(&msg)
        };

        let mut state = openpilot_messaging::state::State::new(
            &["navInstructionCarrot"],
            openpilot_messaging::state::Options::default(),
        )
        .unwrap();
        state.update(11.5, &[make_inst(10_000_000_000)]).unwrap();
        assert!(instruction_fresh(
            state.topic("navInstructionCarrot").unwrap(),
            11.9
        ));
        // Queued 2.1 s after publication even if received 0.1 s ago.
        state.update(12.0, &[make_inst(10_000_000_000)]).unwrap();
        assert!(!instruction_fresh(
            state.topic("navInstructionCarrot").unwrap(),
            12.1
        ));
        // Future log_mono_time or unstamped envelope.
        state.update(12.05, &[make_inst(13_000_000_000)]).unwrap();
        assert!(!instruction_fresh(
            state.topic("navInstructionCarrot").unwrap(),
            12.1
        ));
        state.update(12.08, &[make_inst(0)]).unwrap();
        assert!(!instruction_fresh(
            state.topic("navInstructionCarrot").unwrap(),
            12.1
        ));
    }

    #[test]
    fn loss_blanks_immediately_and_recovery_does_not_wait_for_the_next_blank() {
        use Render::*;
        assert_eq!(render_action(10., 10.1, 0., true, false), Blank);
        // Blank frames are normally held for at least a second.
        assert_eq!(render_action(10.1, 11., 0., false, false), Wait);
        assert_eq!(render_action(10.2, 11., 0., false, true), Draw);
        assert_eq!(render_action(10.3, 10.4, 0., true, true), Wait);
        assert_eq!(render_action(10.4, 10.4, 0., true, true), Draw);
        assert_eq!(render_action(11., 11., 0., false, false), Blank);
    }

    #[test]
    fn recovery_preserves_the_tile_retry_deadline() {
        use Render::*;
        assert_eq!(render_action(10., 11., 12., false, true), Blank);
        assert_eq!(render_action(11., 11., 12., true, true), Blank);
        assert_eq!(render_action(12., 12., 12., true, true), Draw);
        assert_eq!(render_action(12., 13., 12., false, true), Draw);
    }

    #[test]
    fn missing_heading_uses_the_same_route_alignment_as_python() {
        assert_eq!(heading("0"), (false, false));
        assert_eq!(heading("1"), (true, false));
        for mode in ["", "2", "invalid"] {
            assert_eq!(heading(mode), (true, true));
        }
    }

    #[test]
    fn rotating_a_token_of_the_same_length_replaces_the_map_source() {
        let old = TileConfig::Mapbox("first".into());
        let new = TileConfig::Mapbox("other".into());
        assert!(old != new);
        assert_eq!(old.label(), "mapbox");
        assert_eq!(new.label(), "mapbox");
    }

    #[test]
    fn dropping_demand_flushes_an_invalid_blank_map() {
        let path = std::env::temp_dir().join(format!("mapsd-blank-flush-{}", std::process::id()));
        let valid = Map {
            route_id: 9,
            rendered_ns: 1_000_000_000,
            valid: true,
            image: vec![7; MAP_BYTES],
        };
        output::write(&path, &valid).unwrap();
        assert!(output::live(&path, 1_100_000_000));

        // Demand drops (wanted: true -> false), so ready transitions true -> false.
        let action = render_action(10.05, 10.1, 0., true, false);
        assert_eq!(action, Render::Blank);
        assert!(should_write_map(false, false, action));
        assert!(!should_write_map(false, false, Render::Wait));
        assert!(should_write_map(true, true, Render::Draw));

        let blank = Map {
            route_id: 9,
            rendered_ns: 1_200_000_000,
            valid: false,
            image: vec![0; MAP_BYTES],
        };
        if should_write_map(false, false, action) {
            output::write(&path, &blank).unwrap();
        }
        let flushed = output::read(&path).unwrap();
        assert!(!flushed.valid);
        assert_eq!(flushed.image, vec![0; MAP_BYTES]);
        assert!(!output::live(&path, 1_200_000_000));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn dropping_demand_writes_final_idle_preview_once() {
        let dir = std::env::temp_dir().join(format!("mapsd-idle-preview-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();

        // While demanded, preview writes follow the 2 Hz cadence.
        assert!(should_write_preview(true, false, 10.0, 10.0));
        assert!(!should_write_preview(true, false, 10.2, 10.5));
        let ready_img = vec![7u8; MAP_BYTES];
        preview::write(&ready_img, 256, 256, "ready", &dir).unwrap();
        assert_eq!(
            preview::reason(&dir.join("carrot_nav_status.json")).as_deref(),
            Some("ready")
        );

        // Transitioning wanted -> !wanted emits one final "idle" preview even before next_preview.
        let mut idle_preview_pending = true;
        assert!(should_write_preview(false, idle_preview_pending, 10.2, 10.5));
        let blank_img = vec![0u8; MAP_BYTES];
        preview::write(&blank_img, 256, 256, "idle", &dir).unwrap();
        idle_preview_pending = false;
        assert_eq!(
            preview::reason(&dir.join("carrot_nav_status.json")).as_deref(),
            Some("idle")
        );

        // Steady !wanted skips further preview writes.
        assert!(!should_write_preview(
            false,
            idle_preview_pending,
            11.0,
            10.7
        ));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn startup_without_demand_writes_initial_idle_preview_once() {
        let dir = std::env::temp_dir().join(format!(
            "mapsd-startup-idle-preview-{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).unwrap();

        let mut idle_preview_pending = INITIAL_IDLE_PREVIEW_PENDING;
        assert!(idle_preview_pending);
        assert!(should_write_preview(false, idle_preview_pending, 0.0, 0.5));
        let blank_img = vec![0u8; MAP_BYTES];
        preview::write(&blank_img, 256, 256, "idle", &dir).unwrap();
        idle_preview_pending = false;
        assert_eq!(
            preview::reason(&dir.join("carrot_nav_status.json")).as_deref(),
            Some("idle")
        );
        assert!(!should_write_preview(false, idle_preview_pending, 1.0, 0.5));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stock_navi_input_and_instruction_extract_from_cereal_state() {
        let make_navi = |connected: bool| {
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder<'_>>();
            ev.set_valid(true);
            ev.set_log_mono_time(9_900_000_000);
            let mut navi = ev.init_carrot_navi();
            navi.set_connected(connected);
            capnp::serialize::write_message_to_words(&msg)
        };
        let make_cm = |available: bool, x_turn: i32, external: bool| {
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder<'_>>();
            ev.set_valid(true);
            ev.set_log_mono_time(9_900_000_000);
            let mut cm = ev.init_carrot_man();
            cm.set_vehicle_navi_available(available);
            cm.set_x_turn_info(x_turn);
            cm.set_external_route_active(external);
            capnp::serialize::write_message_to_words(&msg)
        };
        let make_cs = |turn_info: i8, source: u8, display_type: u8| {
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder<'_>>();
            ev.set_valid(true);
            ev.set_log_mono_time(9_900_000_000);
            let mut cs = ev.init_car_state();
            cs.set_can_valid(true);
            cs.set_vehicle_navi_turn_info(turn_info);
            cs.set_vehicle_navi_turn_source(source);
            cs.set_vehicle_navi_turn_display_type(display_type);
            cs.set_vehicle_navi_turn_notice_speed_valid(display_type == 0x45);
            capnp::serialize::write_message_to_words(&msg)
        };
        let make_inst = |mtype: &str, mmod: &str, dist: f32| {
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder<'_>>();
            ev.set_valid(true);
            ev.set_log_mono_time(9_900_000_000);
            let mut inst = ev.init_nav_instruction_carrot();
            inst.set_maneuver_type(mtype);
            inst.set_maneuver_modifier(mmod);
            inst.set_maneuver_distance(dist);
            let mut list = inst.init_all_maneuvers(1);
            let mut m0 = list.reborrow().get(0);
            m0.set_type(mtype);
            m0.set_modifier(mmod);
            m0.set_distance(dist);
            capnp::serialize::write_message_to_words(&msg)
        };

        let mut state = State::new(
            &[
                "carrotNavi",
                "carrotMan",
                "carState",
                "navInstructionCarrot",
            ],
            Options::default(),
        )
        .unwrap();
        state
            .update(
                9.9,
                &[
                    make_navi(false),
                    make_cm(true, 2, false),
                    make_cs(2, 1, 0x43),
                    make_inst("turn", "right", 80.0),
                ],
            )
            .unwrap();
        let input = stock_navi_input(&state);
        assert!(stock_navi_map_active(&input, 777, false, true, true));
        assert!(stock_area_requested(&input, 10.0, false, true, true, true));

        let inst = read_nav_instruction(&state).expect("instruction decoded");
        assert_eq!(inst.all_maneuvers.len(), 1);
        assert_eq!(inst.all_maneuvers[0].maneuver_type, "turn");
        assert_eq!(inst.all_maneuvers[0].modifier, "right");
        assert!((inst.all_maneuvers[0].distance - 80.0).abs() < 1e-3);

        state
            .update(9.92, &[make_cm(true, -1, false), make_cs(-1, 1, 0x45)])
            .unwrap();
        let notice = stock_navi_input(&state);
        assert!(stock_notice_probe_active(&notice, 777, false, true, true));
        assert!(!stock_navi_map_active(&notice, 777, false, true, true));

        // Connected carrotNavi blocks both stock-navi synthesis and EV4 off-route area preview.
        state
            .update(
                9.95,
                &[make_navi(true), make_cm(true, -1, false), make_cs(-1, 1, 2)],
            )
            .unwrap();
        let blocked = stock_navi_input(&state);
        assert!(!stock_navi_map_active(&blocked, 777, false, true, true));
        assert!(!stock_area_requested(&blocked, 10.0, false, true, true, false));

        // Disconnected carrotNavi with EV4 off-route 0x02 requests display-only area preview.
        state
            .update(
                9.98,
                &[make_navi(false), make_cm(true, -1, false), make_cs(-1, 1, 2)],
            )
            .unwrap();
        let off_route = stock_navi_input(&state);
        assert!(!stock_navi_map_active(&off_route, 777, false, true, true));
        assert!(stock_area_requested(&off_route, 10.0, false, true, true, false));
    }

    #[test]
    fn nav_missing_branch_capnp_round_trips_into_unmapped_turn() {
        use openpilot_mapsd::unmapped_turn::{
            CameraObservation, CarStateSnapshot, MissingBranchSnapshot, RoadEdge, TopicTiming,
            UnmappedTurn, UnmappedTurnInput,
        };

        let bytes = build_nav_missing_branch(123, 10_000_000_000, 2, 10_010_000_000);
        let mut state = State::new(&["navMissingBranch"], Options::default()).unwrap();
        state.update(10.02, &[bytes]).unwrap();
        let topic = state.topic("navMissingBranch").unwrap();
        assert!(topic.seen && topic.valid);
        let event::Which::NavMissingBranch(Ok(decoded)) = topic.event().unwrap().which().unwrap()
        else {
            panic!("expected navMissingBranch event");
        };
        assert_eq!(decoded.get_route_id(), 123);
        assert_eq!(decoded.get_map_mono_time(), 10_000_000_000);
        assert_eq!(decoded.get_turn_info(), 2);

        let branch = MissingBranchSnapshot {
            valid: topic.valid,
            route_id: decoded.get_route_id(),
            map_mono_time_ns: decoded.get_map_mono_time(),
            turn_info: decoded.get_turn_info(),
        };
        let mut detector = UnmappedTurn::new();
        let xs: Vec<f64> = (0..33i32).map(f64::from).collect();
        let cam = |t: f64| CameraObservation {
            valid: true,
            timestamp_eof_ns: ((t - 0.04) * 1e9) as u64,
            lane_change_off: true,
            road_edges: vec![
                RoadEdge {
                    x: xs.clone(),
                    y: xs.iter().map(|&x| -3.0 + 0.025 * x * x).collect(),
                },
                RoadEdge {
                    x: xs.clone(),
                    y: xs.iter().map(|&x| 3.0 + 0.025 * x * x).collect(),
                },
            ],
            road_edge_stds: vec![0.4, 0.4],
        };
        let mut cs = CarStateSnapshot {
            can_valid: true,
            gear_drive: true,
            v_ego: 4.0,
            yaw_rate: 0.0,
            steering_pressed: false,
            left_blinker: false,
            right_blinker: true,
            left_blindspot: false,
            right_blindspot: false,
            vehicle_navi_turn_source: 1,
            vehicle_navi_turn_display_type: 0x43,
            vehicle_navi_turn_info: 2,
            vehicle_navi_turn_distance: 30.0,
            vehicle_navi_turn_distance_unconfirmed: false,
            vehicle_navi_curve_route_state: 1,
            vehicle_navi_controlled_access_road: false,
            vehicle_navi_right_branch_confirmed: false,
            vehicle_navi_stock_tbt_mono_time_ns: 0,
        };
        let mut step = Maneuver {
            maneuver_type: "turn".into(),
            modifier: "right".into(),
            distance: 30.0,
        };
        for i in 0..101i32 {
            let t = 4.99 + f64::from(i) * 0.05;
            let d = 30.0 - f64::from(i) * 0.2;
            cs.vehicle_navi_turn_distance = d;
            cs.vehicle_navi_stock_tbt_mono_time_ns = ((t - 0.1) * 1e9) as u64;
            step.distance = d;
            let timing = TopicTiming {
                valid: true,
                log_mono_time_ns: ((t - 0.01) * 1e9) as u64,
                recv_time: t - 0.01,
            };
            let input = UnmappedTurnInput {
                nav_instruction_timing: timing,
                car_state_timing: timing,
                carrot_man_timing: timing,
                nav_route_timing: timing,
                nav_route_coordinates_len: 0,
                vehicle_navi_available: true,
                external_route_active: false,
                car_state: &cs,
                first_maneuver: Some(&step),
                missing_branch: &branch,
            };
            assert!(!detector.update(&input, t, 123, 10_000_000_000, true));
            detector.observe(&cam(t));
        }
        cs.vehicle_navi_turn_distance = 9.8;
        cs.vehicle_navi_stock_tbt_mono_time_ns = (9.95 * 1e9) as u64;
        step.distance = 9.8;
        let timing = TopicTiming {
            valid: true,
            log_mono_time_ns: (10.04 * 1e9) as u64,
            recv_time: 10.04,
        };
        let input = UnmappedTurnInput {
            nav_instruction_timing: timing,
            car_state_timing: timing,
            carrot_man_timing: timing,
            nav_route_timing: timing,
            nav_route_coordinates_len: 0,
            vehicle_navi_available: true,
            external_route_active: false,
            car_state: &cs,
            first_maneuver: Some(&step),
            missing_branch: &branch,
        };
        assert!(detector.update(&input, 10.05, 123, 10_000_000_000, true));
    }
}
