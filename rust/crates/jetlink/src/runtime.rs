//! Single RPC worker at the frame thread's priority; native execution stays on
//! the frame thread.
use crate::{
    adapter::Adapter,
    contract,
    rpc::ProxyClient,
    transition::{ControlState, Decision, Outcome, Phase, Source, Transition},
    Deadline, Error,
};
use openpilot_modeld::prediction::DrivingPrediction;
use std::{
    net::Shutdown,
    os::unix::net::UnixStream,
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver, SyncSender, TryRecvError},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

struct Model {
    client: ProxyClient,
    adapter: Adapter,
    noo: Option<crate::noo_v8::Navigation>,
    // Moves with the session between frame and RPC threads. Never refilled
    // while the worker can still read the previous pair.
    warped: Vec<u8>,
}
enum Task {
    Model(Work),
    Map(
        (u64, u64, Vec<u8>),
        SyncSender<Option<crate::noo_v8::PreparedMap>>,
    ),
}
enum Work {
    Connect(PathBuf),
    Infer {
        model: Box<Model>,
        packed: Vec<f32>,
        frame: u32,
        source_sof: u64,
        deadline: Deadline,
        started: Instant,
        /// When the frame thread handed the warped frame to the worker.
        prepared: Instant,
    },
}
/// Where one peer frame spent its time, in the order it happened: camera warp
/// and input packing on the frame thread, the wait for the RPC worker, the
/// request/reply with the daemon (USB and the peer's inference), and parsing.
/// carrot's model.py reports the same split for a slow frame.
#[derive(Clone, Copy, Debug)]
struct Stages {
    warp: Duration,
    handoff: Duration,
    roundtrip: Duration,
    parse: Duration,
}
impl Stages {
    fn total(&self) -> Duration {
        self.warp + self.handoff + self.roundtrip + self.parse
    }
}
fn slow_frame_line(frame: u32, stages: &Stages) -> String {
    let ms = |duration: Duration| duration.as_secs_f64() * 1000.0;
    format!(
        "Jetlink slow frame {frame}: {:.1} ms; warp {:.1}, handoff {:.1}, roundtrip {:.1}, parse {:.1}",
        ms(stages.total()),
        ms(stages.warp),
        ms(stages.handoff),
        ms(stages.roundtrip),
        ms(stages.parse),
    )
}
enum Complete {
    Connected(Box<Model>),
    Inferred {
        model: Box<Model>,
        output: Box<DrivingPrediction>,
        frame: u32,
        stages: Stages,
    },
}
#[derive(Clone, Debug)]
pub struct Status {
    pub decision: Decision,
    pub generation: String,
    pub frame: u32,
    pub execution_ms: f64,
    pub validated: bool,
}
/// Match JoiningModel's hysteresis. Only a new join needs quiet controls.
/// An active peer is handed back to the local model on excess camera loss.
#[derive(Default)]
pub struct CameraGate(u8);

impl CameraGate {
    pub fn observe(&mut self, ratio: f64, engaged: bool, active: bool) -> (bool, bool) {
        if !(0.0..=0.0025).contains(&ratio) {
            if !active {
                self.0 = 10;
            }
            return (false, active && ratio > 0.0075);
        }
        self.0 = self.0.saturating_sub(1);
        (self.0 == 0 && !engaged, false)
    }

    /// True once camera drop hysteresis is clear (independent of engagement).
    pub fn camera_stable(&self) -> bool {
        self.0 == 0
    }
}

pub struct FrameInput {
    pub drop_ratio: f64,
    pub engaged: bool,
    pub controls: ControlState,
    pub frame: u32,
    pub source_sof: u64,
    pub prepare_only: bool,
    pub camera_ready: bool,
    pub desire: [f32; 8],
    pub traffic: [f32; 2],
    pub action: [f32; 2],
    /// N16 or NOO v8 navigation command (zeros without a route).
    pub navigation: [f32; crate::model_spec::NAVIGATION_FLOATS],
    /// Independent camera ID, EOF, speed and curvature for the signed NOO v8 policy.
    pub noo_motion: Option<(u32, u64, f32, f32)>,
    /// Route ID, monotonic expiry and 256x256 luma map from the command snapshot.
    pub noo_map: Option<(u64, u64, Vec<u8>)>,
    /// Parallax motion sample. Passive history carries mode zero and a timestamp. Invalid inputs clear the sample.
    pub parallax_motion: Option<[f32; crate::parallax::MOTION_FLOATS]>,
    /// Local V3 wide camera words, kept separate from the signed V2 packet.
    pub parallax_wide: Vec<f32>,
}
/// How long modeld waits for the peer's answer to one frame: carrot's local
/// client timeout (link.py `timeout=.15`). A frame slower than 50 ms is late,
/// not lost. With a 50 ms budget every late frame swapped the published model
/// to the internal one for five seconds and back, twice a minute in the car.
pub const FRAME_BUDGET_NS: u64 = 150_000_000;
/// A shadow frame slower than this does not qualify the peer for joining.
pub const PROBE_BUDGET: Duration = Duration::from_millis(100);
/// A warm join (JetlinkJoinDriving) needs this many shadow frames in a row
/// answered within a frame period (5 s): a later answer skips the next frame
/// and the peer's history runs unevenly.
pub const WARM_JOIN_FRAMES: u32 = 100;
pub const WARM_FRAME: Duration = Duration::from_millis(50);

/// The peer's frame times over the last two seconds, judged against the
/// comma's 20 Hz. A recurrent graph (N16, Cinque Terre V3) steps its own
/// history once per frame it is sent; a phone that answers in 70 ms (N16 on a
/// Legion Y700's GPU) drops every third camera frame behind it, the graph
/// sees time run unevenly, and its path swung left and right in the car. Too
/// slow on average, the internal model drives and the peer only shadows;
/// it joins again at the usual gate (stopped, or the driver steering) once
/// it is fast again. One slow frame changes nothing.
#[derive(Default)]
pub struct SpeedGate {
    recent: std::collections::VecDeque<f64>,
}
impl SpeedGate {
    /// Joining needs this many frames averaging at most `JOIN_MEAN_MS`.
    pub const JOIN_FRAMES: usize = 20;
    pub const JOIN_MEAN_MS: f64 = 48.0;
    /// Driving, an average over this many frames above `LEAVE_MEAN_MS` leaves.
    pub const LEAVE_FRAMES: usize = 40;
    pub const LEAVE_MEAN_MS: f64 = 52.0;
    pub fn clear(&mut self) {
        self.recent.clear();
    }
    pub fn record(&mut self, ms: f64) {
        if self.recent.len() == Self::LEAVE_FRAMES {
            self.recent.pop_front();
        }
        self.recent.push_back(ms);
    }
    fn mean(&self, frames: usize) -> Option<f64> {
        (self.recent.len() >= frames)
            .then(|| self.recent.iter().rev().take(frames).sum::<f64>() / frames as f64)
    }
    pub fn may_join(&self) -> bool {
        self.mean(Self::JOIN_FRAMES)
            .is_some_and(|mean| mean <= Self::JOIN_MEAN_MS)
    }
    /// The average that makes the driving peer leave, if it is that slow.
    pub fn too_slow(&self) -> Option<f64> {
        self.mean(Self::LEAVE_FRAMES)
            .filter(|mean| *mean > Self::LEAVE_MEAN_MS)
    }
}

#[derive(Clone)]
enum Peer {
    Legacy,
    Off,
    Selected(String),
}

impl Peer {
    fn ssikssik(params: &openpilot_params::Params) -> Self {
        // The manager alone promotes the pending slot; it is never read here.
        // A model queued during inference waits for that promotion
        // (`Runtime::follow_promotion`).
        if !params.get_bool(openpilot_ssikssik::USB).unwrap_or(false) {
            return Self::Off;
        }
        match openpilot_ssikssik::catalog::selected_with_additions(params, None) {
            Ok(Some(entry)) => Self::Selected(entry.sha),
            _ => Self::Off,
        }
    }

    fn accepts(&self, sha: &str) -> bool {
        match self {
            Self::Legacy => true,
            Self::Off => false,
            Self::Selected(expected) => expected == sha,
        }
    }
}

pub struct Runtime {
    peer: Peer,
    /// Re-read when a connected model differs from `peer`.
    selection: Option<openpilot_params::Params>,
    work: Option<SyncSender<Task>>,
    results: Receiver<Result<Complete, Error>>,
    worker: Option<JoinHandle<()>>,
    identity: Option<contract::Identity>,
    selected_sha: String,
    abandoned: bool,
    path: PathBuf,
    transition: Transition,
    model: Option<Box<Model>>,
    pending: bool,
    connecting: bool,
    cancel: Option<UnixStream>,
    retry_at: Instant,
    /// Local outputs produced so far; a cold first execution precedes any join.
    small_runs: u32,
    controls: ControlState,
    deadline: Deadline,
    started: Instant,
    slow_logged: Option<Instant>,
    /// A shadow frame (sent while the internal model is published) answered
    /// within `PROBE_BUDGET` since the last loss. Joining waits for it, so a
    /// peer that stopped answering never blocks the frame thread.
    camera_gate: CameraGate,
    probe_passed: bool,
    /// Shadow frames in a row answered within WARM_FRAME.
    shadow_streak: u32,
    /// The connected graph takes N16 or NOO v8 navigation inputs.
    navigation_model: bool,
    /// The connected graph is the pinned Parallax export.
    parallax_model: bool,
    local_wide: bool,
    speed: SpeedGate,
    /// Stage times of the peer frame collected since the last `begin`.
    last_stages: Option<Stages>,
    frame: u32,
    pub status: Status,
    pub detail: String,
}
impl Runtime {
    pub fn for_ssikssik(path: &Path, params: &openpilot_params::Params) -> Result<Self, Error> {
        let mut runtime = Self::new(path)?;
        runtime.peer = Peer::ssikssik(params);
        runtime.selection = Some(params.clone());
        Ok(runtime)
    }
    /// Construct before assigning the realtime frame thread's scheduler/affinity.
    pub fn new(path: &Path) -> Result<Self, Error> {
        let (work_tx, work_rx) = mpsc::sync_channel::<Task>(1);
        let (result_tx, results) = mpsc::sync_channel(1);
        let worker = thread::Builder::new()
            .name("jetlink-rpc".into())
            .spawn(move || {
                crate::platform::frame_worker();
                while let Ok(work) = work_rx.recv() {
                    let result = match work {
                        Task::Model(job) => execute(job),
                        Task::Map(map, reply) => {
                            // Warp failure drops this frame's private receiver.
                            let _ = reply.send(crate::noo_v8::PreparedMap::new(map));
                            continue;
                        }
                    };
                    if result_tx.send(result).is_err() {
                        break;
                    }
                }
            })?;
        let now = Instant::now();
        Ok(Self {
            peer: Peer::Legacy,
            selection: None,
            work: Some(work_tx),
            results,
            worker: Some(worker),
            identity: None,
            selected_sha: contract::SHA256.into(),
            abandoned: false,
            path: path.to_owned(),
            transition: Transition::default(),
            model: None,
            pending: false,
            connecting: false,
            cancel: None,
            retry_at: now,
            small_runs: 0,
            controls: ControlState {
                join_allowed: false,
                warm_join: false,
            },
            deadline: Deadline(0),
            started: now,
            slow_logged: None,
            camera_gate: CameraGate::default(),
            probe_passed: false,
            shadow_streak: 0,
            navigation_model: false,
            parallax_model: false,
            local_wide: false,
            speed: SpeedGate::default(),
            last_stages: None,
            frame: 0,
            status: Status {
                decision: Decision {
                    source: Source::Native,
                    phase: Phase::Off,
                    loss_latched: false,
                    reset_required: false,
                },
                generation: String::new(),
                frame: 0,
                execution_ms: 0.0,
                validated: false,
            },
            detail: String::new(),
        })
    }
    fn send(&self, work: Work) -> Result<(), Error> {
        self.enqueue(Task::Model(work))
    }
    fn enqueue(&self, work: Task) -> Result<(), Error> {
        self.work
            .as_ref()
            .ok_or(Error::Closed)?
            .try_send(work)
            .map_err(|_| Error::Contract("RPC worker busy or stopped"))
    }
    fn cancel(&mut self) {
        if let Some(stream) = self.cancel.take() {
            if let Err(error) = stream.shutdown(Shutdown::Both) {
                if error.kind() != std::io::ErrorKind::NotConnected {
                    eprintln!("jetlink cancellation: {error}");
                }
            }
        }
    }
    fn persist_fault(&self) {
        let fault = self.path.with_file_name("carrot-jetlink-fault");
        if let Err(error) = crate::fault::write(&fault, crate::now_ns() as f64 * 1e-9) {
            eprintln!("could not persist active Jetlink fault: {error}");
        }
    }
    fn record_inferred_timing(&mut self, elapsed: Duration) {
        // Collected for a frame sent while the internal model was
        // published: a shadow frame, which qualifies (or not) a join.
        self.speed.record(elapsed.as_secs_f64() * 1000.0);
        if self.status.decision.source != Source::Jetlink {
            self.probe_passed = elapsed <= PROBE_BUDGET && self.speed.may_join();
            self.shadow_streak = if elapsed <= WARM_FRAME {
                self.shadow_streak.saturating_add(1)
            } else {
                0
            };
        } else if let Some(mean) = self.speed.too_slow() {
            // Leaves at the next `begin`; the link stays up.
            self.probe_passed = false;
            self.shadow_streak = 0;
            self.detail = format!(
                "Jetlink frames average {mean:.0} ms, over the {} ms a 20 Hz frame allows; the internal model drives",
                SpeedGate::LEAVE_MEAN_MS
            );
            eprintln!("{}", self.detail);
        }
    }
    fn lost(&mut self, error: impl std::fmt::Display) {
        if self.status.decision.source == Source::Jetlink {
            self.persist_fault();
        }
        self.detail = error.to_string().chars().take(240).collect();
        self.probe_passed = false;
        self.shadow_streak = 0;
        // Keep the pinned selection and last-frame diagnostics for retries.
        // Readiness and navigation inputs belong only to a connected graph.
        self.status.validated = false;
        self.navigation_model = false;
        self.parallax_model = false;
        self.local_wide = false;
        self.status.decision = self.transition.update(false, self.controls, Outcome::Lost);
        self.cancel();
        self.model = None;
        self.identity = None;
        self.abandoned = true;
        self.retry_at = Instant::now() + Duration::from_secs(5);
        // A cancelled worker is drained before any new work is submitted.
    }
    /// A link serving the manager's promoted selection runs it. The manager
    /// promotes a pending pick only while parked, and jetlinkd rejoins with
    /// it only then. Without this the run held its startup model and refused
    /// a model switched in P until the next ignition cycle. A model that is
    /// still only pending stays refused, and the peer joins at the usual gate.
    /// Only a stored selection naming this model counts: the startup fallback
    /// for a missing or unknown one is never a promotion.
    fn follow_promotion(&mut self, sha: &str) -> bool {
        let Some(params) = &self.selection else {
            return false;
        };
        if !matches!(self.peer, Peer::Selected(_)) {
            return false;
        }
        let stored = params
            .get(openpilot_ssikssik::ACTIVE)
            .ok()
            .flatten()
            .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok());
        if stored
            .as_ref()
            .and_then(|value| value.get("sha256"))
            .and_then(serde_json::Value::as_str)
            != Some(sha)
        {
            return false;
        }
        let promoted = Peer::ssikssik(params);
        if !promoted.accepts(sha) {
            return false;
        }
        eprintln!("Jetlink selection promoted to {sha}; following it");
        self.peer = promoted;
        true
    }
    fn collect(&mut self, result: Result<Complete, Error>) -> Option<DrivingPrediction> {
        let was_connecting = self.connecting;
        self.pending = false;
        self.connecting = false;
        if self.abandoned {
            self.abandoned = false;
            return None;
        }
        match result {
            Ok(Complete::Connected(model)) => {
                let sha = &model.client.session.spec.sha256;
                // Only a negotiated NOO session may use the Parallax export
                // for Springbok when SsikssikCruiseMode is off.
                let active = if model.client.session.noo_v8 && !self.peer.accepts(sha) {
                    openpilot_ssikssik::catalog::SPRINGBOCK_SHA
                } else {
                    sha.as_str()
                };
                if !self.peer.accepts(active)
                    && !self.follow_promotion(active)
                    && !(active != sha && self.follow_promotion(sha))
                {
                    self.detail = "Jetlink model differs from active selection".into();
                    self.retry_at = Instant::now() + Duration::from_secs(5);
                    return None;
                }
                self.status.generation = crate::rpc::encode_generation(model.client.generation);
                self.identity = Some(model.client.identity.clone());
                self.selected_sha = model.client.session.spec.sha256.clone();
                self.navigation_model = model.client.session.navigation_model();
                self.parallax_model = model.client.session.spec.is_parallax();
                self.local_wide = model.client.session.wide_words() != 0;
                self.speed.clear();
                match model.client.cancel_handle() {
                    Ok(handle) => self.cancel = Some(handle),
                    Err(error) => {
                        self.lost(error);
                        return None;
                    }
                }
                self.model = Some(model);
                self.detail.clear();
                None
            }
            Ok(Complete::Inferred {
                model,
                output,
                frame,
                stages,
            }) => {
                let elapsed = stages.total();
                self.last_stages = Some(stages);
                self.record_inferred_timing(elapsed);
                self.status.execution_ms = elapsed.as_secs_f64() * 1000.0;
                // As carrot's model.py: a frame over 50 ms is reported, at most
                // once a second, and still used.
                if elapsed > Duration::from_millis(50)
                    && self
                        .slow_logged
                        .is_none_or(|at| at.elapsed() >= Duration::from_secs(1))
                {
                    self.slow_logged = Some(Instant::now());
                    eprintln!("{}", slow_frame_line(frame, &stages));
                }
                self.status.frame = frame;
                self.model = Some(model);
                Some(*output)
            }
            Err(error) => {
                if was_connecting {
                    // A missing link socket (`ENOENT`) means jetlinkd has not bound
                    // its local IPC listener yet (waiting/connecting/loading), not
                    // an inference fault. Recording it in `carrot-jetlink-model.json`
                    // masked jetlinkd's real state behind a red os error 2 banner.
                    if matches!(&error, Error::Io(io) if io.kind() == std::io::ErrorKind::NotFound)
                    {
                        self.detail.clear();
                    } else {
                        self.detail = error.to_string().chars().take(240).collect();
                    }
                    self.retry_at = Instant::now() + Duration::from_secs(5);
                } else {
                    self.lost(error);
                }
                None
            }
        }
    }
    /// Match `openpilot/selfdrive/modeld/jetlink/model.py:201,233`: only connect
    /// to `/dev/shm/carrot-jetlink.sock` once `carrot-jetlink.json` reports
    /// `ready` (or, in isolated unit tests without a status file, when the
    /// socket path itself exists).
    fn link_ready_for_connect(&self) -> bool {
        let status_path = self.path.with_file_name("carrot-jetlink.json");
        let saved = crate::status::read_json(&status_path);
        if saved.as_object().is_some_and(|obj| !obj.is_empty()) {
            let now = crate::now_ns() as f64 * 1e-9;
            return crate::status::fresh(&saved, now)
                && saved["state"] == "ready"
                && self.path.exists();
        }
        self.path.exists()
    }
    /// Whether frames should carry N16 or NOO v8 navigation inputs.
    pub fn navigation_model(&self) -> bool {
        self.navigation_model
    }
    /// Unlike navigation_model(), a queued or shadow frame is never reported.
    pub fn navigation_map(&self) -> Option<bool> {
        if self.status.decision.source != Source::Jetlink || self.status.frame != self.frame {
            return None;
        }
        self.model.as_ref()?.client.navigation_map()
    }
    /// Whether the pinned or connected Jetlink model is Parallax.
    pub fn parallax_selected(&self) -> bool {
        self.parallax_model
            || self.selected_sha == crate::parallax::PARALLAX_SHA
            || matches!(&self.peer, Peer::Selected(sha) if sha == crate::parallax::PARALLAX_SHA)
    }
    pub fn local_wide_requested(&self) -> bool {
        // The model itself may be in flight on the worker thread.
        self.local_wide
    }
    pub fn selected_sha(&self) -> &str {
        &self.selected_sha
    }
    pub fn begin(&mut self, input: FrameInput, warp: impl FnOnce(&mut [u8]) -> Result<(), Error>) {
        let FrameInput {
            mut controls,
            drop_ratio,
            engaged,
            frame,
            source_sof,
            prepare_only,
            camera_ready,
            desire,
            traffic,
            action,
            navigation,
            noo_motion,
            noo_map,
            parallax_motion,
            parallax_wide,
        } = input;
        self.started = Instant::now();
        self.last_stages = None;
        self.deadline = Deadline(crate::now_ns().saturating_add(FRAME_BUDGET_NS));
        self.frame = frame;
        if matches!(self.peer, Peer::Selected(_)) {
            let (allow, demote) = self.camera_gate.observe(
                drop_ratio,
                engaged,
                self.status.decision.source == Source::Jetlink,
            );
            // Cold joins (`join_allowed`, which reset model history) still require
            // disengaged controls (`allow`). Warm driving joins (`warm_join`,
            // `JetlinkJoinDriving`) preserve the 100-frame shadowed history and
            // only require clean camera cadence.
            controls.join_allowed &= allow;
            controls.warm_join &=
                (0.0..=0.0025).contains(&drop_ratio) && self.camera_gate.camera_stable();
            if demote {
                self.lost("camera frame loss while using Jetlink");
            }
        }
        self.controls = controls;
        if matches!(self.peer, Peer::Off) {
            self.status.decision.phase = Phase::Off;
            return;
        }
        if self.pending || self.connecting {
            match self.results.try_recv() {
                Ok(result) => {
                    self.collect(result);
                }
                Err(TryRecvError::Empty) => {}
                Err(TryRecvError::Disconnected) => self.lost(Error::Closed),
            }
        }
        if self.model.is_none()
            && !self.pending
            && !self.connecting
            && Instant::now() >= self.retry_at
            && self.link_ready_for_connect()
        {
            self.abandoned = false;
            match self.send(Work::Connect(self.path.clone())) {
                Ok(()) => self.connecting = true,
                Err(error) => self.lost(error),
            }
        }
        let ready = self
            .model
            .as_ref()
            .is_some_and(|model| !model.client.dead())
            && camera_ready
            && self.small_runs >= 3
            && !self.pending;
        self.status.validated = ready;
        // carrot's JoiningModel switches on the first frame and, when the peer
        // does not answer, holds modeld for the whole 150 ms budget every 5 s
        // (dropped frames, commIssue at a standstill). Join only after a
        // shadow frame answered in time; until then frames still go to the
        // peer without being waited for.
        let controls = ControlState {
            warm_join: controls.warm_join && self.shadow_streak >= WARM_JOIN_FRAMES,
            ..controls
        };
        let was_jetlink = self.status.decision.source == Source::Jetlink;
        self.status.decision =
            self.transition
                .update(ready && self.probe_passed, controls, Outcome::None);
        if was_jetlink && self.status.decision.source == Source::Native {
            self.persist_fault();
            self.shadow_streak = 0;
        }
        if !ready {
            return;
        }
        let Some(mut model) = self.model.take() else {
            return;
        };
        if self.status.decision.reset_required {
            model.adapter.reset();
            if let Some(noo) = &mut model.noo {
                noo.reset();
            }
        }
        // A camera gap (`prepare_only`) is not a reason to restart the peer
        // model. carrot's model.py runs the full recurrent graph for each
        // received pair and lets the gap show in pose validity. Resetting here
        // cleared the phone's history every few frames whenever its answers
        // took longer than a frame period, and the published path shook.
        let _ = prepare_only;
        // The RPC worker is idle until we hand it this frame. Prepare NOO
        // pixels while the frame thread dispatches QCOM and copies its output.
        let map_rx = if let Some(map) = noo_map.filter(|(_, expiry, _)| {
            model.noo.is_some() && noo_motion.is_some() && crate::now_ns() < *expiry
        }) {
            let (tx, rx) = mpsc::sync_channel(1);
            if let Err(e) = self.enqueue(Task::Map(map, tx)) {
                self.lost(e);
                return;
            }
            Some(rx)
        } else {
            None
        };
        let prepared = warp(&mut model.warped).and_then(|()| {
            let words = model.client.session.wide_words();
            // A session may first connect during begin(), after the camera was sampled.
            // Skip that policy sample rather than claiming a black, present image.
            let parallax_motion = if words != 0 && parallax_wide.len() != words {
                None
            } else {
                parallax_motion
            };
            let mut packed = model.adapter.prepare_session(
                &model.warped,
                desire,
                traffic,
                action,
                &navigation,
                parallax_motion,
                if model.noo.is_some() {
                    crate::noo_v8::SPEED
                } else {
                    model.client.session.packed_count() - words
                },
            )?;
            if let Some(noo) = &mut model.noo {
                let map = match map_rx {
                    Some(rx) => {
                        rx.recv_timeout(self.deadline.remaining()?)
                            .map_err(|e| match e {
                                mpsc::RecvTimeoutError::Timeout => Error::Deadline,
                                mpsc::RecvTimeoutError::Disconnected => Error::Closed,
                            })?
                    }
                    None => None,
                };
                noo.pack(&mut packed, noo_motion, &navigation, map)?;
            }
            if words != 0 {
                if parallax_motion.is_some() && parallax_wide.len() == words {
                    packed.extend_from_slice(&parallax_wide);
                } else {
                    packed.resize(packed.len() + words, 0.);
                }
            }
            Ok(packed)
        });
        match prepared {
            Ok(packed) => {
                match self.send(Work::Infer {
                    model,
                    packed,
                    frame,
                    source_sof,
                    deadline: self.deadline,
                    started: self.started,
                    prepared: Instant::now(),
                }) {
                    Ok(()) => self.pending = true,
                    Err(error) => self.lost(error),
                }
            }
            Err(error) => self.lost(error),
        }
    }
    /// Warp, hand-off, round trip and parse of this iteration's peer frame in
    /// ms, when one was collected.
    pub fn frame_stages_ms(&self) -> Option<[f64; 4]> {
        let ms = |duration: Duration| duration.as_secs_f64() * 1000.0;
        self.last_stages.map(|stages| {
            [
                ms(stages.warp),
                ms(stages.handoff),
                ms(stages.roundtrip),
                ms(stages.parse),
            ]
        })
    }
    /// True between `begin` and `finish` when this frame went to the peer and
    /// the peer is the published model. carrot's JoiningModel.run does not run
    /// the internal model for such a frame.
    pub fn awaiting_frame(&self) -> bool {
        self.pending && self.status.decision.source == Source::Jetlink
    }
    /// An internal output produced outside `finish` (the fallback run after a
    /// lost peer frame) counts toward the warm-up that precedes a join.
    pub fn count_native_output(&mut self) {
        self.small_runs = self.small_runs.saturating_add(1);
    }
    pub fn finish(&mut self, native: Option<DrivingPrediction>) -> Option<DrivingPrediction> {
        if native.is_some() {
            self.small_runs = self.small_runs.saturating_add(1);
        }
        // While the peer model is the published one its answer is used for
        // every received frame, including frames where the internal model only
        // advanced its history (`native` is None), as carrot's model.py does.
        if self.status.decision.source != Source::Jetlink {
            return native;
        }
        if !self.pending {
            self.lost("No external frame available");
            return native;
        }
        let result = self.deadline.remaining().and_then(|remaining| {
            self.results
                .recv_timeout(remaining)
                .map_err(|_| Error::Deadline)
        });
        match result {
            Ok(result) => {
                let output = self.collect(result);
                if output.is_none() {
                    return native;
                }
                if self.status.frame != self.frame || crate::now_ns() > self.deadline.0 {
                    self.lost(Error::Deadline);
                    native
                } else {
                    output
                }
            }
            Err(error) => {
                self.lost(error);
                native
            }
        }
    }
    pub fn valid_at_publish(&mut self) -> bool {
        if self.status.decision.source == Source::Jetlink && crate::now_ns() > self.deadline.0 {
            self.lost("Jetlink publication exceeded its frame budget");
            return false;
        }
        !(self.status.decision.loss_latched && crate::now_ns() > self.deadline.0)
    }
}
fn execute(work: Work) -> Result<Complete, Error> {
    match work {
        Work::Connect(path) => {
            let client = ProxyClient::connect(&path)?;
            let adapter = Adapter::for_spec(&client.session.spec)?;
            Ok(Complete::Connected(Box::new(Model {
                noo: client
                    .session
                    .noo_v8
                    .then(crate::noo_v8::Navigation::new)
                    .transpose()?,
                client,
                adapter,
                warped: vec![0; contract::WARPED_BYTES],
            })))
        }
        Work::Infer {
            mut model,
            packed,
            frame,
            source_sof,
            deadline,
            started,
            prepared,
        } => {
            let picked_up = Instant::now();
            model.client.set_source_sof(source_sof);
            let values = model.client.infer(
                frame,
                &model.warped,
                &packed,
                deadline,
                model.adapter.reset_next(),
            )?;
            let replied = Instant::now();
            let mut output = Box::new(model.adapter.parse(&values, deadline)?);
            output.parallax_head = model.client.session.parallax_head();
            if let Some(noo) = &mut model.noo {
                output.noo_corrections = noo.predict(&values)?;
                deadline.remaining()?;
            }
            Ok(Complete::Inferred {
                model,
                output,
                frame,
                stages: Stages {
                    warp: prepared.saturating_duration_since(started),
                    handoff: picked_up.saturating_duration_since(prepared),
                    roundtrip: replied.saturating_duration_since(picked_up),
                    parse: replied.elapsed(),
                },
            })
        }
    }
}
impl Drop for Runtime {
    fn drop(&mut self) {
        self.cancel();
        self.work.take();
        // Connect is bounded at 500ms and inference by FRAME_BUDGET_NS.
        let until = Instant::now() + Duration::from_millis(600);
        while self
            .worker
            .as_ref()
            .is_some_and(|worker| !worker.is_finished())
            && Instant::now() < until
        {
            match self.results.recv_timeout(Duration::from_millis(5)) {
                Ok(_) => {}
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }
        if let Some(worker) = self.worker.take() {
            if worker.is_finished() {
                if worker.join().is_err() {
                    eprintln!("jetlink RPC worker panicked");
                }
            } else {
                eprintln!("jetlink RPC worker did not stop within 600ms");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn expired_peer_drops_session_health_but_keeps_the_pinned_choice() {
        let root = tempfile::tempdir().unwrap();
        let mut runtime = Runtime::new(&root.path().join("mock")).unwrap();
        let selected = crate::jetson_pick::T6W5_SHA;
        runtime.peer = Peer::Selected(selected.to_owned());
        runtime.selected_sha = selected.to_owned();
        runtime.navigation_model = true;
        runtime.status.validated = true;
        runtime.probe_passed = true;
        runtime.shadow_streak = WARM_JOIN_FRAMES;
        runtime.controls.join_allowed = true;
        runtime.status.decision = runtime
            .transition
            .update(true, runtime.controls, Outcome::Valid);
        assert_eq!(runtime.status.decision.source, Source::Jetlink);
        let before = Instant::now();
        runtime.deadline = Deadline(0);
        assert!(!runtime.valid_at_publish());
        assert_eq!(runtime.status.decision.source, Source::Native);
        assert_eq!(runtime.status.decision.phase, Phase::Lost);
        assert!(!runtime.status.validated);
        assert!(!runtime.navigation_model());
        assert!(!runtime.probe_passed);
        assert_eq!(runtime.shadow_streak, 0);
        assert!(runtime.retry_at >= before + Duration::from_secs(5));
        assert!(runtime.peer.accepts(selected));
        assert!(!runtime.peer.accepts("wrong model"));
        assert_eq!(runtime.selected_sha(), selected);
        assert!(runtime.collect(Err(Error::Closed)).is_none());
        assert!(!runtime.abandoned);
        assert!(!runtime.status.validated);
    }

    #[test]
    fn active_usb_selection_is_pinned_and_never_reads_next() {
        use openpilot_ssikssik::{ACTIVE, MODELS, NEXT, USB};
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        let set = |key, sha: &str| {
            params
                .put(
                    key,
                    serde_json::json!({"sha256":sha}).to_string().as_bytes(),
                )
                .unwrap();
        };
        assert!(matches!(Peer::ssikssik(&params), Peer::Off));
        params.put_bool(USB, true).unwrap();
        for &(sha, _, _) in MODELS.iter() {
            set(ACTIVE, sha);
            let other = MODELS.iter().find(|m| m.0 != sha).unwrap().0;
            set(NEXT, other);
            let peer = Peer::ssikssik(&params);
            assert!(peer.accepts(sha));
            assert!(!peer.accepts(other));
            set(ACTIVE, other);
            assert!(!peer.accepts(other));
        }
        // Unknown/stale active SHA falls back to FAIRY (matching openpilot/jetlink_models.py:selected_sha).
        set(ACTIVE, "invalid");
        let fallback = Peer::ssikssik(&params);
        assert!(fallback.accepts(openpilot_ssikssik::catalog::FAIRY_SHA));
        assert!(!fallback.accepts("invalid"));
    }

    /// A session as jetlinkd hands it over: the owner's hello names the model.
    fn connected(spec: &str) -> Box<Model> {
        let spec: serde_json::Value = serde_json::from_str(spec).unwrap();
        let (mut owner, stream) = UnixStream::pair().unwrap();
        let hello = thread::spawn(move || {
            let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
            assert_eq!(crate::rpc::recv_packet(&mut owner, deadline).unwrap(), b"H");
            let hello = crate::rpc::Hello {
                ready: true,
                generation: crate::rpc::encode_generation([7; 16]),
                spec,
                identity: contract::Identity::new(),
                protocol: 3,
                shared_input: false,
                map_status_v1: false,
                parallax: None,
                noo_v8: None,
                ssikssik_noo_v8: None,
            };
            let mut reply = vec![b'J'];
            reply.extend(serde_json::to_vec(&hello).unwrap());
            crate::rpc::send_packet(&mut owner, &reply, deadline).unwrap();
        });
        let client = ProxyClient::from_stream(stream).unwrap();
        hello.join().unwrap();
        let adapter = Adapter::for_spec(&client.session.spec).unwrap();
        Box::new(Model {
            noo: None,
            client,
            adapter,
            warped: vec![0; contract::WARPED_BYTES],
        })
    }

    #[test]
    fn a_model_switched_in_park_runs_once_the_manager_promotes_it() {
        use crate::jetson_pick::{LS2_L10B_SHA, T6W5_SHA};
        use openpilot_ssikssik::{catalog::FAIRY_SHA, ACTIVE, NEXT, USB};
        const LS2: &str = include_str!("../data/ls2nav.json");
        // Selection only looks at the model id; the LS2 graph stands in for
        // the other models' contracts.
        let spec_as = |sha: &str| {
            let mut spec = serde_json::from_str::<serde_json::Value>(LS2).unwrap();
            spec["sha256"] = sha.into();
            spec.to_string()
        };
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        let set = |key, sha: &str| {
            params
                .put(
                    key,
                    serde_json::json!({"sha256": sha}).to_string().as_bytes(),
                )
                .unwrap();
        };
        params.put_bool(USB, true).unwrap();
        set(ACTIVE, T6W5_SHA);
        let mut runtime = Runtime::for_ssikssik(&root.path().join("mock"), &params).unwrap();

        // T6w5 drives, then its link drops when jetlinkd switches the Jetson.
        assert!(runtime
            .collect(Ok(Complete::Connected(connected(&spec_as(T6W5_SHA)))))
            .is_none());
        assert!(runtime.model.is_some());
        runtime.status.validated = true;
        runtime.probe_passed = true;
        runtime.shadow_streak = WARM_JOIN_FRAMES;
        runtime.controls.join_allowed = true;
        runtime.status.decision = runtime
            .transition
            .update(true, runtime.controls, Outcome::Valid);
        assert_eq!(runtime.status.decision.source, Source::Jetlink);
        runtime.lost("Jetlink session closed");
        // The cancelled in-flight frame is drained before the next connection.
        assert!(runtime.collect(Err(Error::Closed)).is_none());
        assert_eq!(runtime.status.decision.source, Source::Native);

        // Picked while driving: only queued, so the link to it stays refused.
        set(NEXT, LS2_L10B_SHA);
        assert!(runtime
            .collect(Ok(Complete::Connected(connected(LS2))))
            .is_none());
        assert!(runtime.model.is_none());
        assert_eq!(
            runtime.detail,
            "Jetlink model differs from active selection"
        );
        assert!(!runtime.peer.accepts(LS2_L10B_SHA));

        // The manager promoted it in P and jetlinkd rejoined with it. In the
        // car (2026-12-19) the Jetson was ready on L10B while drivingd held T6w5.
        set(ACTIVE, LS2_L10B_SHA);
        assert!(runtime
            .collect(Ok(Complete::Connected(connected(LS2))))
            .is_none());
        assert!(runtime.model.is_some());
        assert!(runtime.detail.is_empty());
        assert_eq!(runtime.selected_sha(), LS2_L10B_SHA);
        assert!(runtime.navigation_model());
        assert!(runtime.peer.accepts(LS2_L10B_SHA));
        assert!(!runtime.peer.accepts(T6W5_SHA));
        // Connecting is not joining: the new model qualifies from scratch
        // while the internal model drives.
        assert_eq!(runtime.status.decision.source, Source::Native);
        assert!(!runtime.status.validated);
        assert!(!runtime.probe_passed);
        assert_eq!(runtime.shadow_streak, 0);

        // A missing, corrupt or unknown selection falls back to FAIRY at
        // startup, but that fallback is never followed as a promotion.
        let fairy = spec_as(FAIRY_SHA);
        for stored in [
            None,
            Some(&b"not json"[..]),
            Some(&br#"{"sha256":"invalid"}"#[..]),
        ] {
            match stored {
                Some(bytes) => params.put(ACTIVE, bytes).unwrap(),
                None => params.remove(ACTIVE).unwrap(),
            }
            assert!(Peer::ssikssik(&params).accepts(FAIRY_SHA));
            runtime.model = None;
            assert!(runtime
                .collect(Ok(Complete::Connected(connected(&fairy))))
                .is_none());
            assert!(runtime.model.is_none());
            assert!(runtime.peer.accepts(LS2_L10B_SHA));
        }

        // Turning USB off is never followed into a model.
        params.put_bool(USB, false).unwrap();
        set(ACTIVE, T6W5_SHA);
        assert!(runtime
            .collect(Ok(Complete::Connected(connected(&spec_as(T6W5_SHA)))))
            .is_none());
        assert!(runtime.model.is_none());

        // A runtime without the ssikssik selection keeps its pinned peer.
        let mut pinned = Runtime::new(&root.path().join("mock")).unwrap();
        pinned.peer = Peer::Selected(T6W5_SHA.to_owned());
        params.put_bool(USB, true).unwrap();
        set(ACTIVE, LS2_L10B_SHA);
        assert!(pinned
            .collect(Ok(Complete::Connected(connected(LS2))))
            .is_none());
        assert!(pinned.model.is_none());
    }

    #[test]
    fn speed_gate_keeps_a_fast_peer_and_benches_a_slow_one() {
        let mut gate = SpeedGate::default();
        for _ in 0..19 {
            gate.record(45.);
        }
        assert!(!gate.may_join(), "too few frames to judge");
        gate.record(45.);
        assert!(gate.may_join());
        // The user's N16 on a Snapdragon 8 Gen 2 (route cb4): 45.5 ms on
        // average, one frame in thirty over 50 ms, a rare one near 97 ms.
        for i in 0..80 {
            gate.record(match i % 30 {
                0 => 52.,
                15 if i == 45 => 97.,
                _ => 45.5,
            });
        }
        assert!(
            gate.too_slow().is_none(),
            "a rare slow frame never benches it"
        );
        for _ in 0..20 {
            gate.record(45.5);
        }
        assert!(gate.may_join());
        // N16 on a Legion Y700's GPU.
        let mut slow = SpeedGate::default();
        for _ in 0..40 {
            slow.record(70.);
        }
        assert!(!slow.may_join());
        assert!(slow
            .too_slow()
            .is_some_and(|mean| (mean - 70.).abs() < 1e-9));
        slow.clear();
        assert!(slow.too_slow().is_none());
    }

    #[test]
    fn slow_frame_line_keeps_the_total_first_and_names_each_stage() {
        let stages = Stages {
            warp: Duration::from_micros(4_200),
            handoff: Duration::from_micros(300),
            roundtrip: Duration::from_micros(57_000),
            parse: Duration::from_micros(1_500),
        };
        assert_eq!(stages.total(), Duration::from_micros(63_000));
        assert_eq!(
            slow_frame_line(812, &stages),
            "Jetlink slow frame 812: 63.0 ms; warp 4.2, handoff 0.3, roundtrip 57.0, parse 1.5"
        );
    }

    fn test_frame_input(camera_ready: bool) -> FrameInput {
        FrameInput {
            drop_ratio: 0.0,
            engaged: true,
            controls: ControlState {
                join_allowed: false,
                warm_join: true,
            },
            frame: 1,
            source_sof: 0,
            prepare_only: false,
            camera_ready,
            desire: [0.0; 8],
            traffic: [1.0, 0.0],
            action: [0.0; 2],
            navigation: [0.0; crate::model_spec::NAVIGATION_FLOATS],
            noo_motion: None,
            noo_map: None,
            parallax_motion: None,
            parallax_wide: Vec::new(),
        }
    }

    #[test]
    fn map_preparation_survives_an_abandoned_frame() {
        let runtime = Runtime::new(Path::new("/unused")).unwrap();
        for i in 1..=2 {
            let (tx, rx) = mpsc::sync_channel(1);
            runtime
                .work
                .as_ref()
                .unwrap()
                .send(Task::Map((i, u64::MAX, vec![i as u8; 65536]), tx))
                .unwrap();
            if i == 1 {
                drop(rx);
                continue;
            }
            let map = rx.recv_timeout(Duration::from_secs(2)).unwrap();
            let mut nav = crate::noo_v8::Navigation::new().unwrap();
            let mut packed = vec![0.; crate::noo_v8::SPEED];
            nav.pack(&mut packed, Some((2, 1, 2., 0.)), &[0.; 47], map)
                .unwrap();
            assert_eq!(crate::noo_v8::compact_map(&packed).unwrap(), vec![2; 65536]);
        }
    }

    #[test]
    fn speed_gate_handback_writes_fault_and_resets_shadow_streak() {
        let root = tempfile::tempdir().unwrap();
        let fault = root.path().join("carrot-jetlink-fault");
        let mut runtime = Runtime::new(&root.path().join("carrot-jetlink.sock")).unwrap();
        runtime.retry_at = Instant::now() + Duration::from_secs(60);
        runtime.probe_passed = true;
        runtime.shadow_streak = WARM_JOIN_FRAMES;
        runtime.controls.join_allowed = true;
        runtime.status.decision = runtime
            .transition
            .update(true, runtime.controls, Outcome::Valid);
        assert_eq!(runtime.status.decision.source, Source::Jetlink);
        assert!(!fault.exists());

        for _ in 0..SpeedGate::LEAVE_FRAMES {
            runtime.record_inferred_timing(Duration::from_millis(70));
        }
        assert!(!runtime.probe_passed);
        assert_eq!(runtime.shadow_streak, 0);
        assert!(runtime.detail.contains("70 ms"));

        runtime.begin(test_frame_input(true), |_| Ok(()));
        assert_eq!(runtime.status.decision.source, Source::Native);
        assert_eq!(runtime.shadow_streak, 0);
        let written =
            std::fs::read_to_string(&fault).expect("handback must write carrot-jetlink-fault");
        let ts: f64 = written.trim().parse().expect("finite monotonic seconds");
        assert!(ts.is_finite() && ts >= 0.0);
    }

    #[test]
    fn ready_drop_handback_writes_fault_and_resets_shadow_streak() {
        let root = tempfile::tempdir().unwrap();
        let fault = root.path().join("carrot-jetlink-fault");
        let mut runtime = Runtime::new(&root.path().join("carrot-jetlink.sock")).unwrap();
        runtime.retry_at = Instant::now() + Duration::from_secs(60);
        runtime.probe_passed = true;
        runtime.shadow_streak = WARM_JOIN_FRAMES;
        runtime.controls.join_allowed = true;
        runtime.status.decision = runtime
            .transition
            .update(true, runtime.controls, Outcome::Valid);
        assert_eq!(runtime.status.decision.source, Source::Jetlink);
        assert!(!fault.exists());

        // camera_ready drops while active -> silent Jetlink -> Native transition must fault.
        runtime.begin(test_frame_input(false), |_| Ok(()));
        assert_eq!(runtime.status.decision.source, Source::Native);
        assert_eq!(runtime.shadow_streak, 0);
        let written = std::fs::read_to_string(&fault)
            .expect("ready drop handback must write carrot-jetlink-fault");
        let ts: f64 = written.trim().parse().expect("finite monotonic seconds");
        assert!(ts.is_finite() && ts >= 0.0);
    }

    #[test]
    fn missing_link_socket_never_records_spurious_enoent_error() {
        let root = tempfile::tempdir().unwrap();
        let sock = root.path().join("carrot-jetlink.sock");
        let status = root.path().join("carrot-jetlink.json");
        let now = crate::now_ns() as f64 * 1e-9;
        crate::status::write(
            &status,
            &serde_json::json!({
                "state": "connecting",
                "updated": now,
                "transport": "usb",
                "error": "",
            }),
        )
        .unwrap();

        let mut runtime = Runtime::new(&sock).unwrap();
        assert!(!runtime.link_ready_for_connect());
        runtime.begin(test_frame_input(true), |_| Ok(()));
        assert!(
            !runtime.connecting,
            "must not connect while jetlinkd is not ready"
        );
        assert!(
            runtime.detail.is_empty(),
            "must not record os error 2 while socket is absent: {:?}",
            runtime.detail
        );

        // Even if a race unlinks the socket mid-connect, ENOENT clears detail
        // instead of poisoning carrot-jetlink-model.json.
        runtime.connecting = true;
        runtime.detail = "stale".into();
        let enoent = std::io::Error::from(std::io::ErrorKind::NotFound);
        assert!(runtime.collect(Err(Error::Io(enoent))).is_none());
        assert!(runtime.detail.is_empty());

        // Real non-NotFound connect errors are still reported.
        runtime.connecting = true;
        assert!(runtime
            .collect(Err(Error::Contract("owner handshake")))
            .is_none());
        assert!(runtime.detail.contains("owner handshake"));
    }

    #[test]
    fn selected_peer_warm_joins_while_engaged_without_history_reset_and_respects_camera_hysteresis()
    {
        use crate::jetson_pick::T6W5_SHA;
        use openpilot_ssikssik::{ACTIVE, USB};
        const LS2: &str = include_str!("../data/ls2nav.json");
        let spec_as = |sha: &str| {
            let mut spec = serde_json::from_str::<serde_json::Value>(LS2).unwrap();
            spec["sha256"] = sha.into();
            spec.to_string()
        };
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        params.put_bool(USB, true).unwrap();
        params
            .put(
                ACTIVE,
                serde_json::json!({"sha256": T6W5_SHA})
                    .to_string()
                    .as_bytes(),
            )
            .unwrap();

        let make_runtime = || {
            let mut runtime = Runtime::for_ssikssik(&root.path().join("mock"), &params).unwrap();
            runtime.retry_at = Instant::now() + Duration::from_secs(60);
            assert!(runtime
                .collect(Ok(Complete::Connected(connected(&spec_as(T6W5_SHA)))))
                .is_none());
            runtime.small_runs = 3;
            runtime.probe_passed = true;
            runtime.shadow_streak = WARM_JOIN_FRAMES;
            runtime
        };

        // 1. Cold join (`join_allowed` only) stays blocked while engaged (e.g. Always-On Lateral).
        let mut cold = make_runtime();
        let mut input = test_frame_input(true);
        input.engaged = true;
        input.controls = ControlState {
            join_allowed: true,
            warm_join: false,
        };
        cold.begin(input, |_| Ok(()));
        assert!(!cold.controls.join_allowed);
        assert_eq!(cold.status.decision.source, Source::Native);
        assert_eq!(cold.status.decision.phase, Phase::Ready);

        // 2. Warm join while engaged respects camera drop hysteresis (10 clean frames)
        //    and joins without resetting the 100-frame shadowed history even if `join_allowed`
        //    was also set by steeringPressed.
        let mut warm = make_runtime();
        let mut burst = test_frame_input(false);
        burst.engaged = true;
        burst.drop_ratio = 0.01;
        burst.controls = ControlState {
            join_allowed: true,
            warm_join: true,
        };
        warm.begin(burst, |_| Ok(()));
        assert!(!warm.controls.warm_join);
        assert!(!warm.controls.join_allowed);
        assert_eq!(warm.status.decision.source, Source::Native);

        for _ in 0..9 {
            let mut cooldown = test_frame_input(false);
            cooldown.engaged = true;
            cooldown.drop_ratio = 0.0025;
            cooldown.controls = ControlState {
                join_allowed: true,
                warm_join: true,
            };
            warm.begin(cooldown, |_| Ok(()));
            assert!(!warm.controls.warm_join);
            assert_eq!(warm.status.decision.source, Source::Native);
        }

        // 10th clean frame clears hysteresis and activates Jetlink with `reset_required == false`.
        let mut ready_frame = test_frame_input(true);
        ready_frame.engaged = true;
        ready_frame.drop_ratio = 0.0;
        ready_frame.controls = ControlState {
            join_allowed: true,
            warm_join: true,
        };
        warm.begin(ready_frame, |_| Ok(()));
        assert!(!warm.controls.join_allowed);
        assert!(warm.controls.warm_join);
        assert_eq!(warm.status.decision.source, Source::Jetlink);
        assert_eq!(warm.status.decision.phase, Phase::Active);
        assert!(
            !warm.status.decision.reset_required,
            "warm join while engaged must keep shadowed history instead of resetting"
        );
    }
}

#[cfg(test)]
mod camera_gate_tests {
    use super::CameraGate;

    #[test]
    fn camera_hysteresis_only_blocks_new_joins() {
        let mut camera = CameraGate::default();
        assert_eq!(camera.observe(0., false, false), (true, false));
        for ratio in [0.01, f64::NAN, -1., 0.0025001] {
            assert_eq!(camera.observe(ratio, false, false), (false, false));
            for _ in 0..9 {
                assert!(!camera.observe(0.0025, false, false).0);
            }
        }
        assert!(!camera.observe(0., true, false).0);
        assert!(camera.observe(0., false, false).0);
        assert!(!camera.observe(0.0075, true, true).1);
        assert!(camera.observe(0.0075001, true, true).1);
    }
}
