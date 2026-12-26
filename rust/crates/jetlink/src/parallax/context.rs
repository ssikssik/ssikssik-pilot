//! Port of `openpilot/selfdrive/modeld/parallax/context/runtime.py` (`History` + `Context`).
use super::{
    bank::{Places, PoseBank, SLOTS},
    f16::{f16_to_f32, f32_to_f16},
    geometry::{cells_from_slots, from_grid, prepare_slot, PreparedSlot},
    npz::{NpyArray, NpyData},
};
use std::{
    collections::{HashMap, VecDeque},
    sync::Arc,
};

const SLOTS_S: [f64; 3] = [3.0, 8.0, 20.0];
const SLOTS_M: [f64; 3] = [15.0, 40.0, 80.0];
const TTL: f64 = 300.0;
const RATE: f64 = 20.0;
const PATH_TIMES: [f64; 4] = [1.0, 2.0, 3.0, 5.0];

pub(super) struct Stats {
    mass_mean: Vec<f64>,
    mass_std: Vec<f64>,
    center: [f64; 24],
    scale: [f64; 24],
    diffmean: [[f64; 24]; 4],
    diffstd: [[f64; 24]; 4],
    mean: [f64; 512],
    std: [f64; 512],
    proj: Vec<f64>, // [512, 64]
    grid_mean: [f32; 512],
    grid_std: [f32; 512],
}

fn take_f64(
    map: &HashMap<String, NpyArray>,
    name: &str,
    shape: &[usize],
) -> Result<Vec<f64>, String> {
    let arr = map
        .get(name)
        .ok_or_else(|| format!("missing stats tensor {name}"))?;
    if arr.shape != shape {
        return Err(format!("unexpected shape for stats {name}"));
    }
    match &arr.data {
        NpyData::F32(v) if v.iter().all(|x| x.is_finite()) => {
            Ok(v.iter().copied().map(f64::from).collect())
        }
        _ => Err(format!("invalid float64 stats tensor {name}")),
    }
}

fn take_f32(
    map: &HashMap<String, NpyArray>,
    name: &str,
    shape: &[usize],
) -> Result<Vec<f32>, String> {
    let arr = map
        .get(name)
        .ok_or_else(|| format!("missing stats tensor {name}"))?;
    if arr.shape != shape {
        return Err(format!("unexpected shape for stats {name}"));
    }
    match &arr.data {
        NpyData::F32(v) if v.iter().all(|x| x.is_finite()) => Ok(v.clone()),
        _ => Err(format!("invalid float32 stats tensor {name}")),
    }
}

pub(super) fn load_stats_from_map(map: &HashMap<String, NpyArray>) -> Result<Stats, String> {
    let ctx_f64 = |name: &str, shape: &[usize]| -> Result<Vec<f64>, String> {
        take_f64(map, &format!("ctx.{name}"), shape)
    };
    let ctx_f32 = |name: &str, shape: &[usize]| -> Result<Vec<f32>, String> {
        take_f32(map, &format!("ctx.{name}"), shape)
    };
    let center: [f64; 24] = ctx_f64("center", &[24])?
        .try_into()
        .map_err(|_| "stats center len".to_owned())?;
    let scale: [f64; 24] = ctx_f64("scale", &[24])?
        .try_into()
        .map_err(|_| "stats scale len".to_owned())?;
    let dm = ctx_f64("diffmean", &[4, 24])?;
    let ds = ctx_f64("diffstd", &[4, 24])?;
    let mut diffmean = [[0.0_f64; 24]; 4];
    let mut diffstd = [[0.0_f64; 24]; 4];
    for r in 0..4 {
        diffmean[r].copy_from_slice(&dm[r * 24..(r + 1) * 24]);
        diffstd[r].copy_from_slice(&ds[r * 24..(r + 1) * 24]);
    }
    let mean: [f64; 512] = ctx_f64("mean", &[512])?
        .try_into()
        .map_err(|_| "stats mean len".to_owned())?;
    let std: [f64; 512] = ctx_f64("std", &[512])?
        .try_into()
        .map_err(|_| "stats std len".to_owned())?;
    let proj = ctx_f64("proj", &[512, 64])?;
    let grid_mean: [f32; 512] = ctx_f32("grid_mean", &[512])?
        .try_into()
        .map_err(|_| "stats grid_mean len".to_owned())?;
    let grid_std: [f32; 512] = ctx_f32("grid_std", &[512])?
        .try_into()
        .map_err(|_| "stats grid_std len".to_owned())?;
    Ok(Stats {
        mass_mean: ctx_f64("mass_mean", &[4])?,
        mass_std: ctx_f64("mass_std", &[4])?,
        center,
        scale,
        diffmean,
        diffstd,
        mean,
        std,
        proj,
        grid_mean,
        grid_std,
    })
}

pub(super) fn statistics() -> Result<&'static Stats, String> {
    super::assets().map(|assets| &assets.stats)
}

fn project(stats: &Stats, summary: &[f32; 512]) -> [f32; 64] {
    let mut row = [0.0_f64; 512];
    for i in 0..512 {
        row[i] = ((f64::from(summary[i]) - stats.mean[i]) / stats.std[i]).clamp(-6.0, 6.0);
    }
    let mut out = [0.0_f32; 64];
    // Same summation order per output, eight outputs side by side.
    for (block, dst) in out.chunks_exact_mut(8).enumerate() {
        let mut acc = [0.0_f64; 8];
        for (&x, weights) in row.iter().zip(stats.proj.chunks_exact(64)) {
            for (a, &w) in acc.iter_mut().zip(&weights[block * 8..block * 8 + 8]) {
                *a += x * w;
            }
        }
        for (d, a) in dst.iter_mut().zip(acc) {
            *d = a.clamp(-6.0, 6.0) as f32;
        }
    }
    out
}

struct HistoryRow {
    time: f64,
    station: f64,
    eligible: bool,
    memory: [f32; 64],
}

pub struct History {
    rows: VecDeque<HistoryRow>,
    places: Places,
    /// Entry number in `places` = position in `rows` + rows pruned.
    pruned: usize,
    /// Metres along the driven path. Reverse takes them back.
    distance: f64,
    pub tick: i64,
    now: f64,
    station: f64,
}

impl Default for History {
    fn default() -> Self {
        Self::new()
    }
}

impl History {
    #[must_use]
    pub fn new() -> Self {
        Self {
            rows: VecDeque::new(),
            places: Places::default(),
            pruned: 0,
            distance: 0.0,
            tick: -1,
            now: 0.0,
            station: 0.0,
        }
    }

    fn update(&mut self, stats: &Stats, speed: f64, summary: &[f32; 512], frame_id: u64) {
        self.tick += 1;
        self.now = self.tick as f64 / RATE;
        self.station = self.distance;
        // Rows go by age alone. A car that backs up needs a row again that was too far behind it.
        while self
            .rows
            .front()
            .is_some_and(|row| self.now - row.time > TTL)
        {
            self.rows.pop_front();
            self.pruned += 1;
        }
        self.places.prune(self.pruned);
        // Match the 5 Hz training taps by camera frame ID, including after a restart.
        if frame_id % 4 == 2 {
            self.places.add(self.station, self.pruned + self.rows.len());
            self.rows.push_back(HistoryRow {
                time: self.now,
                station: self.station,
                eligible: self.tick + 1 >= 136,
                memory: project(stats, summary),
            });
        }
        self.distance += speed.clamp(-45.0, 45.0) * 0.05;
    }

    fn context(&self) -> ([[f32; 72]; 6], [bool; 6]) {
        let mut older = [[0.0_f32; 72]; 6];
        let mut valid = [false; 6];
        if let Some(last) = self.rows.back() {
            if self.now - last.time <= 0.215 {
                for i in 0..6 {
                    let pos = if i < 3 {
                        self.rows
                            .partition_point(|row| row.time <= self.now - SLOTS_S[i])
                    } else {
                        self.places
                            .newest(self.station - SLOTS_M[i - 3])
                            .map_or(0, |number| number + 1 - self.pruned)
                    };
                    if pos == 0 {
                        continue;
                    }
                    let row = &self.rows[pos - 1];
                    if !row.eligible {
                        continue;
                    }
                    let age = self.now - row.time;
                    let distance = self.station - row.station;
                    let expired = if i < 3 {
                        age > SLOTS_S[i] + 0.215
                    } else {
                        age > TTL || distance > SLOTS_M[i - 3] + 8.0
                    };
                    if age < 2.0 || expired {
                        continue;
                    }
                    valid[i] = true;
                    older[i][..64].copy_from_slice(&row.memory);
                    older[i][64 + i] = 1.0;
                    older[i][70] = (age.ln_1p() / 3.0) as f32;
                    older[i][71] = (distance.max(0.).ln_1p() / 5.0) as f32;
                }
            }
        }
        (older, valid)
    }
}

#[derive(Default)]
struct LampSide {
    on_since: Option<f64>,
    last_on: Option<(f64, f64)>,
    duration: f64,
}

#[derive(Default)]
pub(super) struct Lamps {
    rows: VecDeque<(u64, f64, [f32; 2])>,
    sides: [LampSide; 2],
    seconds: f64,
    metres: f64,
    reversed: bool,
}

impl Lamps {
    fn observe(&mut self, frame: u64, speed: f64, left: bool, right: bool) {
        self.seconds += 1. / RATE;
        self.metres += speed / RATE;
        self.reversed |= speed < 0.;
        for (side, on) in self.sides.iter_mut().zip([left, right]) {
            if on {
                side.duration = self.seconds - *side.on_since.get_or_insert(self.seconds);
                side.last_on = Some((self.seconds, self.metres));
            } else {
                side.on_since = None;
            }
        }
        if self.rows.len() == (TTL * RATE) as usize + 8 {
            self.rows.pop_front();
        }
        self.rows
            .push_back((frame, self.metres, [left as u8 as f32, right as u8 as f32]));
    }

    pub(super) fn columns(&self) -> [f32; 80] {
        let mut out = [0.; 80];
        if let Some(&(frame, _, _)) = self.rows.back() {
            for (i, back) in (0..32).map(|i| i * 4).chain([160, 400]).enumerate() {
                let index = self
                    .rows
                    .partition_point(|r| r.0 < frame.saturating_sub(back));
                out[2 * i..2 * i + 2].copy_from_slice(&self.rows[index].2);
            }
            for (i, back) in SLOTS_M.iter().enumerate() {
                // The first row after the car was last that far behind this place.
                let behind = |r: &(u64, f64, [f32; 2])| r.1 < self.metres - back;
                let index = if self.reversed {
                    self.rows.iter().rposition(behind).map_or(0, |i| i + 1)
                } else {
                    self.rows.partition_point(behind)
                };
                out[68 + 2 * i..70 + 2 * i].copy_from_slice(&self.rows[index].2);
            }
        }
        for (i, side) in self.sides.iter().enumerate() {
            let (sec, m) = side
                .last_on
                .unwrap_or((f64::NEG_INFINITY, f64::NEG_INFINITY));
            out[74 + 3 * i] = (self.seconds - sec).min(60.).ln_1p() as f32;
            out[75 + 3 * i] = (self.metres - m).clamp(0., 500.).ln_1p() as f32;
            out[76 + 3 * i] = side.duration.ln_1p() as f32;
        }
        out
    }
}

pub struct ContextOutput {
    pub(super) signals: [[f32; 80]; 2],
    pub(super) past: [Option<Arc<super::head::PastFrame>>; super::head::COUNT],
    pub x: [[f32; 40]; 4],
    pub valid: [bool; 4],
    pub sig: [[f32; 5]; 4],
    pub summary: [f32; 64],
    pub grid: Box<[[f32; 512]; 32]>,
    pub older: [[f32; 72]; 6],
    pub available: [bool; 6],
    pub cells: Box<[[[f32; 36]; 128]; 8]>,
    pub history: [bool; 8],
    pub edges: [Vec<[f32; 36]>; 8],
    /// The root term of the newest slot's own side net. None also leaves `edges` empty.
    pub(super) side_root: Option<[f32; 96]>,
}

struct View {
    real: bool,
    frame_id: u64,
    timestamp_ns: u64,
    grid: Arc<[[f32; 512]; 32]>,
    summary: [f32; 512],
    indices: [i32; SLOTS],
    mask: [bool; SLOTS],
    delta: [[f32; 4]; SLOTS],
}

#[derive(Clone)]
struct LastInputs {
    v: f64,
    k: f64,
    left: bool,
    right: bool,
    lanes: [f64; 4],
    poly: [[f64; 5]; 2],
    grid: Arc<[[f32; 512]; 32]>,
    summary: [f32; 512],
    stage: Arc<[[f32; 24]; 128]>,
}

pub struct Context {
    stats: &'static Stats,
    max_bridge: u64,
    pub rhd: bool,
    pub last_frame_id: Option<u64>,
    pub timestamp_ns: Option<u64>,
    history: History,
    snap: PoseBank,
    frames: HashMap<i64, PreparedSlot>,
    strips: HashMap<u64, Vec<u8>>,
    wides: HashMap<u64, Vec<u8>>,
    edge_tokens: std::collections::BTreeMap<u64, Vec<f32>>,
    side_scratch: super::side::Scratch,
    /// Source frame and its tokens, encoded by `prepare_strips` ahead of `add_strips`.
    pub(crate) prepared: Option<(u64, Vec<f32>)>,
    /// Answers of the newest slot's own net, by frame ID.
    side_answers: std::collections::BTreeMap<u64, Vec<f32>>,
    pub(super) side_work: super::sidenet::Work,
    tick_frame: HashMap<i64, u64>,
    views: VecDeque<View>,
    past: std::collections::BTreeMap<u64, Arc<super::head::PastFrame>>,
    lamps: Lamps,
    blindspots: Lamps,
    pub(super) blindspot: [bool; 2],
    motion: VecDeque<[f64; 2]>,
    tokens: VecDeque<[f64; 24]>,
    side: i32,
    lamp_ticks: i64,
    lamp_distance: f64,
    previous_speed: f64,
    pub source_frame: Option<u64>,
    pub source_timestamp_ns: Option<u64>,
    last_inputs: Option<LastInputs>,
}

impl Context {
    pub fn new(max_bridge: u64) -> Result<Self, String> {
        let stats = statistics()?;
        Ok(Self {
            stats,
            max_bridge,
            rhd: false,
            last_frame_id: None,
            timestamp_ns: None,
            history: History::new(),
            snap: PoseBank::training(TTL),
            frames: HashMap::new(),
            strips: HashMap::new(),
            wides: HashMap::new(),
            edge_tokens: Default::default(),
            side_scratch: super::side::Scratch::default(),
            prepared: None,
            side_answers: Default::default(),
            side_work: super::sidenet::Work::inline(),
            tick_frame: HashMap::new(),
            views: VecDeque::with_capacity(3),
            past: Default::default(),
            lamps: Lamps::default(),
            blindspots: Lamps::default(),
            blindspot: [false; 2],
            motion: VecDeque::with_capacity(27),
            tokens: VecDeque::with_capacity(31),
            side: 0,
            lamp_ticks: 0,
            lamp_distance: 0.0,
            previous_speed: 0.0,
            source_frame: None,
            source_timestamp_ns: None,
            last_inputs: None,
        })
    }

    pub fn reset(&mut self) {
        self.last_frame_id = None;
        self.timestamp_ns = None;
        self.history = History::new();
        self.snap = PoseBank::training(TTL);
        self.frames.clear();
        self.strips.clear();
        self.wides.clear();
        self.edge_tokens.clear();
        self.side_scratch = super::side::Scratch::default();
        self.prepared = None;
        self.side_answers.clear();
        self.side_work.discard();
        self.tick_frame.clear();
        self.views.clear();
        self.past.clear();
        self.lamps = Lamps::default();
        self.blindspots = Lamps::default();
        self.motion.clear();
        self.tokens.clear();
        self.side = 0;
        self.lamp_ticks = 0;
        self.lamp_distance = 0.0;
        self.previous_speed = 0.0;
        self.source_frame = None;
        self.source_timestamp_ns = None;
        self.last_inputs = None;
    }

    pub fn discontinuous(&self, frame_id: u64, timestamp_ns: u64) -> Result<bool, String> {
        let (Some(last_id), Some(last_ts)) = (self.last_frame_id, self.timestamp_ns) else {
            return Ok(false);
        };
        if frame_id <= last_id || timestamp_ns <= last_ts {
            return Err("Duplicate or out-of-order camera sample".to_owned());
        }
        let step = frame_id - last_id;
        let bridge = if self.last_inputs.is_some() {
            self.max_bridge
        } else {
            0
        };
        let dt = u128::from(timestamp_ns - last_ts);
        let step128 = u128::from(step);
        let continuous =
            step <= bridge + 1 && 35_000_000 * step128 <= dt && dt <= 65_000_000 * step128;
        Ok(!continuous)
    }

    fn observe(
        &mut self,
        v: f64,
        k: f64,
        left: bool,
        right: bool,
        lanes: [f64; 4],
        poly: [[f64; 5]; 2],
    ) {
        // The metres count reverse as negative. The head's own speed and heading read it as standing.
        let (signed, v) = (v, v.max(0.));
        let side = i32::from(right) - i32::from(left);
        if side != 0 && side == self.side {
            self.lamp_ticks += 1;
            self.lamp_distance += (self.previous_speed + signed) / (2.0 * RATE);
        } else {
            self.lamp_ticks = 0;
            self.lamp_distance = 0.0;
        }
        self.side = side;
        self.previous_speed = signed;

        let lamps = [
            f64::from(side),
            if side != 0 { 1.0 } else { 0.0 },
            (self.lamp_ticks as f64 / RATE).ln_1p(),
            self.lamp_distance.max(0.).ln_1p(),
        ];

        if self.motion.len() == 27 {
            self.motion.pop_front();
        }
        self.motion.push_back([v, k * v]);

        let velocity_change = if self.motion.len() > 20 {
            v - self.motion[self.motion.len() - 21][0]
        } else {
            0.0
        };
        let dh = if self.motion.len() == 27 {
            let mut sum = 0.0_f64;
            for m in 0..20 {
                sum += (1.0 / RATE) * (self.motion[m + 1][1] + self.motion[m][1]) / 2.0;
            }
            sum
        } else {
            0.0
        };

        let mut token = [0.0_f64; 24];
        token[0] = v;
        token[1] = velocity_change;
        token[2] = dh.to_degrees();
        token[3..7].copy_from_slice(&lanes);

        for (ti, &t) in PATH_TIMES.iter().enumerate() {
            let mut t_pow = t;
            let mut y_pos = 0.0_f64;
            let mut vx = 0.0_f64;
            let mut vy = 0.0_f64;
            let mut deriv_pow = 1.0_f64;
            for deg in 1..=4 {
                let d_mult = (deg as f64) * deriv_pow;
                y_pos += t_pow * poly[1][deg];
                vx += d_mult * poly[0][deg];
                vy += d_mult * poly[1][deg];
                deriv_pow = t_pow;
                t_pow *= t;
            }
            let base = 7 + ti * 3;
            token[base] = y_pos;
            token[base + 1] = vx.hypot(vy) - v;
            token[base + 2] = vy.atan2(vx.max(1.0)).to_degrees();
        }
        token[19..23].copy_from_slice(&lamps);
        token[23] = v * dh;

        if self.tokens.len() == 31 {
            self.tokens.pop_front();
        }
        self.tokens.push_back(token);
    }

    /// Tokens of the source frame that `frame` adds. They only read strips of
    /// earlier frames. `None` without that source frame.
    fn encode_source(&mut self, frame: u64) -> Result<Option<(u64, Vec<f32>)>, String> {
        let Some(source) = frame.checked_sub(1) else {
            return Ok(None);
        };
        let Some(now) = self.strips.get(&source) else {
            return Ok(None);
        };
        let previous = source
            .checked_sub(10)
            .and_then(|id| self.strips.get(&id))
            .unwrap_or(now);
        let tokens = super::side::encode_into(now, previous, &mut self.side_scratch)?;
        Ok(Some((source, tokens)))
    }

    /// Encode what `add_strips(frame)` will need while the Jetson runs Big.
    /// No history changes here, and an error is left for `add_strips` to report.
    pub(super) fn prepare_strips(&mut self, frame: u64) {
        self.prepared = self.encode_source(frame).ok().flatten();
    }

    pub(super) fn add_strips(
        &mut self,
        frame: u64,
        pixels: &[f32],
        wide: &[f32],
    ) -> Result<(), String> {
        let prepared = self.prepared.take();
        let encoded = match prepared {
            Some((source, tokens)) if source.checked_add(1) == Some(frame) => {
                Some((source, tokens))
            }
            _ => self.encode_source(frame)?,
        };
        let data = pixels
            .iter()
            .flat_map(|&v| (v as u16).to_le_bytes())
            .collect();
        self.strips.insert(frame, data);
        self.strips.retain(|&id, _| id >= frame.saturating_sub(24));
        if let Some((source, tokens)) = encoded {
            self.edge_tokens.insert(source, tokens);
        }
        // The answer of the frame before, which is the source frame of this frame's forecast.
        if let Some(answer) = self.side_work.collect()? {
            self.side_answers.insert(answer.frame, answer.look);
            self.side_answers
                .retain(|&id, _| id >= answer.frame.saturating_sub(24));
        }
        self.wides.retain(|&id, _| id >= frame.saturating_sub(10));
        if wide.is_empty() {
            return Ok(());
        }
        self.wides.insert(
            frame,
            wide.iter()
                .flat_map(|&v| (v as u16).to_le_bytes())
                .collect(),
        );
        if self.side_work.free() {
            let pictures = self.side_pictures(frame);
            self.side_work.enqueue(frame, pictures)?;
        }
        Ok(())
    }

    /// The wide net was trained with black pictures for both missing lookbacks.
    fn side_pictures(&self, frame: u64) -> Vec<u8> {
        let mut pictures = vec![0; 3 * super::WIDE_WORDS * 2];
        for (dst, back) in pictures
            .chunks_exact_mut(super::WIDE_WORDS * 2)
            .zip([0, 10, 4])
        {
            if let Some(picture) = frame.checked_sub(back).and_then(|id| self.wides.get(&id)) {
                dst.copy_from_slice(picture);
            }
        }
        pictures
    }

    fn build_inputs(&mut self) -> Result<ContextOutput, String> {
        let states = [
            self.tokens[30],
            self.tokens[20],
            self.tokens[10],
            self.tokens[0],
        ];
        let s = self.stats;
        let mut x = [[0.0_f32; 40]; 4];
        let mut sig = [[0.0_f32; 5]; 4];
        let rhd_f = if self.rhd { 1.0_f32 } else { 0.0_f32 };
        for r in 0..4 {
            let mut col = 0;
            for c in 0..24 {
                if (19..=22).contains(&c) {
                    continue;
                }
                x[r][col] = ((states[r][c] - s.center[c]) / s.scale[c]).clamp(-6.0, 6.0) as f32;
                col += 1;
            }
            for c in 0..24 {
                if (19..=22).contains(&c) {
                    continue;
                }
                x[r][col] = ((states[0][c] - states[r][c] - s.diffmean[r][c]) / s.diffstd[r][c])
                    .clamp(-6.0, 6.0) as f32;
                col += 1;
            }
            sig[r] = [
                if states[r][19] < 0.0 { 1.0 } else { 0.0 },
                if states[r][19] > 0.0 { 1.0 } else { 0.0 },
                (states[r][21] / 3.0) as f32,
                (states[r][22] / 5.0) as f32,
                rhd_f,
            ];
        }

        // Skip the current view and any synthesized copies in a bridged gap.
        let view = self
            .views
            .iter()
            .rev()
            .skip(1)
            .find(|view| view.real)
            .ok_or_else(|| "missing delayed Parallax view".to_owned())?;
        self.source_frame = Some(view.frame_id);
        self.source_timestamp_ns = Some(view.timestamp_ns);
        let summary = project(s, &view.summary);
        let mut visual = Box::new([[0.0_f32; 512]; 32]);
        for r in 0..32 {
            for c in 0..512 {
                visual[r][c] = (view.grid[r][c] - s.grid_mean[c]) / s.grid_std[c];
            }
        }
        let (older, available) = self.history.context();
        let mut slot_refs = Vec::with_capacity(SLOTS);
        for &idx in &view.indices {
            let slot = self
                .frames
                .get(&i64::from(idx))
                .ok_or_else(|| format!("missing Parallax frame slot {idx}"))?;
            slot_refs.push(slot);
        }
        let slots: [&PreparedSlot; 8] = [
            slot_refs[0],
            slot_refs[1],
            slot_refs[2],
            slot_refs[3],
            slot_refs[4],
            slot_refs[5],
            slot_refs[6],
            slot_refs[7],
        ];
        let mut cells = cells_from_slots(slots, &view.delta)?;
        let shared = &super::head::weights()?.occ;
        for cell in cells.iter_mut().flatten() {
            for i in 0..4 {
                let mass = f64::from(cell[24 + i]) * f64::from(shared.std[i].max(1e-6))
                    + f64::from(shared.mean[i]);
                cell[24 + i] =
                    ((mass - s.mass_mean[i]) / s.mass_std[i].max(1e-6)).clamp(-6., 6.) as f32;
            }
        }
        let history = view.mask;
        let mut edges = std::array::from_fn(|_| Vec::new());
        // Without an answer for the newest slot there is no side view at all, as in training.
        let answer = self
            .tick_frame
            .get(&i64::from(view.indices[0]))
            .and_then(|&id| {
                self.side_answers
                    .range(id.saturating_sub(4)..=id)
                    .next_back()
            })
            .map(|(_, answer)| answer.as_slice());
        let side_root = answer.map(|a| std::array::from_fn(|i| a[i]));
        if let Some(answer) = answer {
            edges[0] = super::side::newest_cells(&answer[96..], view.delta[0].map(f64::from))?;
        }
        for (slot, &tick) in view.indices.iter().enumerate().skip(1) {
            if !history[slot] || answer.is_none() {
                continue;
            }
            if let Some(&id) = self.tick_frame.get(&i64::from(tick)) {
                if let Some((_, tokens)) = self
                    .edge_tokens
                    .range(id.saturating_sub(4)..=id)
                    .next_back()
                {
                    edges[slot] =
                        super::side::cells(tokens, slot, view.delta[slot].map(f64::from))?;
                }
            }
        }
        Ok(ContextOutput {
            signals: [self.lamps.columns(), self.blindspots.columns()],
            past: std::array::from_fn(|i| {
                view.frame_id
                    .checked_sub((i as u64 + 1) * super::head::STRIDE)
                    .and_then(|f| self.past.get(&f).cloned())
            }),
            edges,
            side_root,
            x,
            valid: [true; 4],
            sig,
            summary,
            grid: visual,
            older,
            available,
            cells,
            history,
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn advance(
        &mut self,
        frame_id: u64,
        timestamp_ns: u64,
        v: f64,
        k: f64,
        left: bool,
        right: bool,
        lanes: Option<[f64; 4]>,
        poly: Option<[[f64; 5]; 2]>,
        grid: Arc<[[f32; 512]; 32]>,
        summary: [f32; 512],
        stage: Arc<[[f32; 24]; 128]>,
        prefix: bool,
        build_output: bool,
        real: bool,
    ) -> Result<Option<ContextOutput>, String> {
        self.last_frame_id = Some(frame_id);
        self.timestamp_ns = Some(timestamp_ns);
        self.history.update(self.stats, v, &summary, frame_id);
        let i = self.history.tick;
        let idx = i32::try_from(i).map_err(|_| "Parallax tick overflow".to_owned())?;
        let (indices, mask, delta) =
            self.snap
                .step(idx, i as f64 / RATE, v, v * k, Some((i + 3) as f64 / RATE))?;
        let occ = from_grid(&grid)?;
        let slot = prepare_slot(&stage, &occ)?;
        self.frames.insert(i, slot);
        self.tick_frame.insert(i, frame_id);
        if let Some(old) = self.tick_frame.remove(&(i - (TTL * RATE) as i64 - 6)) {
            while self
                .edge_tokens
                .first_key_value()
                .is_some_and(|(&id, _)| id < old.saturating_sub(24))
            {
                self.edge_tokens.pop_first();
            }
        }
        self.frames.remove(&(i - (TTL * RATE) as i64 - 6));

        if real {
            let oldest =
                frame_id.saturating_sub(super::head::STRIDE * super::head::COUNT as u64 + 8);
            while self
                .past
                .first_key_value()
                .is_some_and(|(&f, _)| f < oldest)
            {
                self.past.pop_first();
            }
            self.past
                .insert(frame_id, Arc::new(super::head::past_frame(&grid)?));
        }
        let view_grid = Arc::clone(&grid);
        if self.views.len() as u64 >= self.max_bridge.saturating_add(3) {
            self.views.pop_front();
        }
        self.views.push_back(View {
            real,
            frame_id,
            timestamp_ns,
            grid: view_grid,
            summary,
            indices,
            mask,
            delta,
        });
        if prefix {
            return Ok(None);
        }
        let lanes = lanes.ok_or_else(|| "missing lanes".to_owned())?;
        let poly = poly.ok_or_else(|| "missing poly".to_owned())?;
        self.last_inputs = Some(LastInputs {
            v,
            k,
            left,
            right,
            lanes,
            poly,
            grid,
            summary,
            stage,
        });
        self.lamps.observe(frame_id, v, left, right);
        self.blindspots
            .observe(frame_id, v, self.blindspot[0], self.blindspot[1]);
        self.observe(v, k, left, right, lanes, poly);
        if build_output && self.tokens.len() == 31 {
            Ok(Some(self.build_inputs()?))
        } else {
            Ok(None)
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        frame_id: u64,
        timestamp_ns: u64,
        speed: f64,
        curvature: f64,
        left: bool,
        right: bool,
        lanes: Option<[f64; 4]>,
        path: Option<[[f64; 5]; 2]>,
        visual: Box<[[f32; 512]; 32]>,
        early: &[[f32; 24]; 128],
        off_summary: [f32; 512],
        prefix: bool,
    ) -> Result<Option<ContextOutput>, String> {
        self.step_with_output(
            frame_id,
            timestamp_ns,
            speed,
            curvature,
            left,
            right,
            lanes,
            path,
            visual,
            early,
            off_summary,
            prefix,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step_with_output(
        &mut self,
        frame_id: u64,
        timestamp_ns: u64,
        speed: f64,
        curvature: f64,
        left: bool,
        right: bool,
        lanes: Option<[f64; 4]>,
        path: Option<[[f64; 5]; 2]>,
        visual: Box<[[f32; 512]; 32]>,
        early: &[[f32; 24]; 128],
        off_summary: [f32; 512],
        prefix: bool,
        build_output: bool,
    ) -> Result<Option<ContextOutput>, String> {
        match self.discontinuous(frame_id, timestamp_ns) {
            Ok(true) => self.reset(),
            Ok(false) => {}
            Err(e) => {
                self.reset();
                return Err(e);
            }
        }
        if prefix && !self.tokens.is_empty() {
            return Err("Extra prefix must precede the main sequence".to_owned());
        }
        let mut stage = Box::new([[0.0_f32; 24]; 128]);
        for c in 0..128 {
            for k in 0..24 {
                stage[c][k] = f16_to_f32(f32_to_f16(early[c][k]));
            }
        }
        if !speed.is_finite()
            || !curvature.is_finite()
            || !stage.iter().flatten().all(|v| v.is_finite())
            || !visual.iter().flatten().all(|v| v.is_finite())
            || !off_summary.iter().all(|v| v.is_finite())
        {
            self.reset();
            return Err("Nonfinite motion or image taps".to_owned());
        }
        if !prefix {
            let (Some(lines), Some(poly)) = (lanes, path) else {
                self.reset();
                return Err("Invalid lane, path or signal data".to_owned());
            };
            if !lines.iter().all(|v| v.is_finite()) || !poly.iter().flatten().all(|v| v.is_finite())
            {
                self.reset();
                return Err("Invalid lane, path or signal data".to_owned());
            }
        }
        if let (Some(first_id), Some(first_ts)) = (self.last_frame_id, self.timestamp_ns) {
            if frame_id > first_id + 1 {
                let missing = frame_id - first_id;
                let last = self
                    .last_inputs
                    .clone()
                    .ok_or_else(|| "missing previous Parallax inputs for bridge".to_owned())?;
                for j in 1..missing {
                    let ts_j = first_ts
                        + ((u128::from(timestamp_ns - first_ts) * u128::from(j))
                            / u128::from(missing)) as u64;
                    self.advance(
                        first_id + j,
                        ts_j,
                        last.v,
                        last.k,
                        last.left,
                        last.right,
                        Some(last.lanes),
                        Some(last.poly),
                        Arc::clone(&last.grid),
                        last.summary,
                        Arc::clone(&last.stage),
                        false,
                        false,
                        false,
                    )?;
                }
            }
        }
        let mut off_summary = [0.0; 512];
        for row in visual.iter() {
            for (mean, &x) in off_summary.iter_mut().zip(row) {
                *mean += x / 32.;
            }
        }
        self.advance(
            frame_id,
            timestamp_ns,
            speed,
            curvature,
            left,
            right,
            lanes,
            path,
            Arc::from(visual),
            off_summary,
            Arc::from(stage),
            prefix,
            build_output,
            true,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lamp_lookbacks_preserve_duration_and_separate_both_sides() {
        let mut lamps = Lamps::default();
        let unseen = lamps.columns();
        assert_eq!(unseen[74], 60_f64.ln_1p() as f32);
        assert_eq!(unseen[78], 500_f64.ln_1p() as f32);
        for i in 0..=400 {
            lamps.observe(
                i,
                20.,
                matches!(i, 0 | 240 | 385 | 396..=398),
                matches!(i, 320 | 360 | 400),
            );
        }
        let now = lamps.columns();
        assert_eq!(&now[..4], &[0., 1., 1., 0.]);
        assert_eq!(&now[64..74], &[1., 0., 1., 0., 1., 0., 0., 1., 0., 1.]);
        assert_eq!(now[74], 0.1_f64.ln_1p() as f32);
        assert_eq!(now[75], 2_f64.ln_1p() as f32);
        assert_eq!(now[76], 0.1_f64.ln_1p() as f32);
        assert_eq!(&now[77..], &[0., 0., 0.]);
    }

    #[test]
    fn history_uses_camera_phase_even_after_a_gap() {
        let mut context = Context::new(2).unwrap();
        for start in [1000, 1101, 1203] {
            for id in start..start + 16 {
                context
                    .step(
                        id,
                        id * 50_000_000,
                        10.,
                        0.,
                        false,
                        false,
                        Some([0.; 4]),
                        Some([[0.; 5]; 2]),
                        Box::new([[0.; 512]; 32]),
                        &[[0.; 24]; 128],
                        [0.; 512],
                        false,
                    )
                    .unwrap();
            }
            assert_eq!(context.history.rows.len(), 4);
            for row in &context.history.rows {
                let id = start + (row.time * RATE).round() as u64;
                assert_eq!(id % 4, 2);
            }
        }
    }

    #[test]
    fn two_missing_frames_keep_the_last_real_source_only_within_bridge_limit() {
        let step = |ctx: &mut Context, id: u64| {
            ctx.step(
                id,
                id * 50_000_000,
                12.0,
                0.001,
                false,
                false,
                Some([0.0; 4]),
                Some([[0.0; 5]; 2]),
                Box::new([[0.0; 512]; 32]),
                &[[0.0; 24]; 128],
                [0.0; 512],
                false,
            )
            .unwrap()
        };
        for limit in [1, 2] {
            let mut ctx = Context::new(limit).unwrap();
            for id in 0..40 {
                step(&mut ctx, id);
            }
            let result = step(&mut ctx, 42);
            if limit == 1 {
                assert!(result.is_none());
                assert_eq!(ctx.source_frame, None);
            } else {
                assert!(result.is_some());
                assert_eq!(ctx.source_frame, Some(39));
                assert_eq!(ctx.source_timestamp_ns, Some(39 * 50_000_000));
                assert!(step(&mut ctx, 43).is_some());
                assert_eq!(ctx.source_frame, Some(42));
                assert_eq!(ctx.source_timestamp_ns, Some(42 * 50_000_000));
            }
        }
    }

    #[test]
    fn fresh_context_has_no_history_and_history_only_skips_output_with_exact_parity() {
        let mut passive = Context::new(1).unwrap();
        let mut active = Context::new(1).unwrap();
        assert!(passive.frames.is_empty());
        assert!(passive.strips.is_empty());
        assert!(passive.edge_tokens.is_empty());
        assert!(passive.tick_frame.is_empty());
        assert!(passive.views.is_empty());
        assert!(passive.tokens.is_empty());
        assert!(passive.history.rows.is_empty());

        for i in 0..=40_u64 {
            let mut visual = Box::new([[0.0_f32; 512]; 32]);
            visual[0][0] = i as f32 * 0.01;
            let mut early = [[0.0_f32; 24]; 128];
            early[0][0] = (i as f32) * 0.02;
            let out_p = passive
                .step_with_output(
                    i,
                    i * 50_000_000,
                    12.0,
                    0.001,
                    false,
                    false,
                    Some([0.0; 4]),
                    Some([[0.0; 5]; 2]),
                    visual.clone(),
                    &early,
                    [0.0; 512],
                    false,
                    i == 40,
                )
                .unwrap();
            let out_a = active
                .step_with_output(
                    i,
                    i * 50_000_000,
                    12.0,
                    0.001,
                    false,
                    false,
                    Some([0.0; 4]),
                    Some([[0.0; 5]; 2]),
                    visual,
                    &early,
                    [0.0; 512],
                    false,
                    true,
                )
                .unwrap();
            if i < 40 {
                assert!(out_p.is_none());
            } else {
                let p = out_p.expect("output built on active frame");
                let a = out_a.expect("active output");
                assert_eq!(p.x, a.x);
                assert_eq!(p.sig, a.sig);
                assert_eq!(p.summary, a.summary);
                assert_eq!(p.grid, a.grid);
                assert_eq!(p.older, a.older);
                assert_eq!(p.available, a.available);
                assert_eq!(p.cells, a.cells);
                assert_eq!(p.history, a.history);
                assert_eq!(p.edges, a.edges);
                assert_eq!(passive.source_frame, active.source_frame);
                assert_eq!(passive.source_timestamp_ns, active.source_timestamp_ns);
            }
        }
    }
}
