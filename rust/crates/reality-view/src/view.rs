//! `View` of net.py without its net: what the processor works out for each stage,
//! and which buffers go into it.
use crate::{
    lens::{Lens, FLAT, USUAL},
    pose::{axes, focal, norm, swung, EYE, HEIGHT, WIDTH},
};
use serde::Deserialize;
use std::{f64::consts::PI, fmt};

/// Cells of the block across.
const NY: usize = 80;
/// m: the cells are `CELL` wide near the car and grow with the distance from it.
const BEND: f64 = 9.;
const CELL: f64 = 0.46;
/// Cells of the ring: 2.5 degrees each, 12 degrees down to 38 up.
const RING_W: usize = 144;
const RING_H: usize = 20;
/// Cells of what the features say about each of the two pictures (512 x 256).
const CROP_W: usize = 128;
const CROP_H: usize = 64;
/// m.
const CAMERA_UP: f64 = 1.22;
/// Radians: the tables for the wide picture are made anew when the calibration
/// has moved so much.
const NEW_LENS: f64 = 0.0017;
/// The block is laid anew under the car after so many m or radians, or when the
/// car goes back so many m.
const NEW_BLOCK_M: f64 = 6.;
const NEW_BLOCK_TURN: f64 = 0.35;
const NEW_BLOCK_BACK: f64 = 3.;
/// The two pictures show nothing beyond this wedge ahead of the car: m to the
/// side.
const SEEN_SIDE: f64 = 0.6;
const ROAD_Y: usize = 192;
/// Places on each ray in the block of our own car.
const OWN_STEPS: f64 = 14.;

/// What the exporter took from the net's file.
#[derive(Debug, Deserialize)]
struct Conf {
    nx: usize,
    car_x: f64,
    road_nx: usize,
    far_clear: f64,
    c: usize,
    c_ring: usize,
    c_road: usize,
    c_look: usize,
    looks: usize,
    kept: usize,
    first: usize,
    columns: usize,
    rows: usize,
    cols: usize,
    own_rays: usize,
    front: bool,
    wide: f64,
    #[serde(rename = "box")]
    car: [[f64; 3]; 2],
    own_box: [[f64; 3]; 2],
    crops: [[[f64; 3]; 3]; 2],
}

/// The graphics chip, or what stands for it in a test.
pub trait Chip {
    type Buffer: Copy + fmt::Debug;
    type Error: From<Fault>;
    fn parts(&self, stage: &str) -> Result<usize, Self::Error>;
    fn outputs(&self, stage: &str) -> Result<Vec<Self::Buffer>, Self::Error>;
    fn allocate(&mut self, bytes: usize) -> Result<Self::Buffer, Self::Error>;
    fn write(&mut self, buffer: Self::Buffer, bytes: &[u8]) -> Result<(), Self::Error>;
    fn read(&self, buffer: Self::Buffer, bytes: usize) -> Result<&[u8], Self::Error>;
    fn clear(&mut self, buffer: Self::Buffer, bytes: usize) -> Result<(), Self::Error>;
    fn copy(
        &mut self,
        from: Self::Buffer,
        to: Self::Buffer,
        bytes: usize,
    ) -> Result<(), Self::Error>;
    /// One part of a stage, to its end.
    fn run(&mut self, stage: &str, part: usize, inputs: &[Self::Buffer])
        -> Result<(), Self::Error>;
}

/// The recorded net is not the one that this code knows.
#[derive(Debug)]
pub struct Fault(pub String);
impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "reality view: {}", self.0)
    }
}
impl std::error::Error for Fault {}

fn floats(values: impl IntoIterator<Item = f64>) -> Vec<u8> {
    values
        .into_iter()
        .flat_map(|v| (v as f32).to_le_bytes())
        .collect()
}
fn numbers(values: impl IntoIterator<Item = usize>) -> Vec<u8> {
    values
        .into_iter()
        .flat_map(|v| (v as i32).to_le_bytes())
        .collect()
}
fn cell(x: f64, zero: f64) -> f64 {
    (x / BEND).asinh() * BEND / CELL + zero
}

/// Where the car stands in a part of the memory: m ahead, m left, radians left.
type Place = [f64; 3];
fn on(place: &mut Place, motion: Place) {
    let (s, k) = place[2].sin_cos();
    place[0] += k * motion[0] - s * motion[1];
    place[1] += s * motion[0] + k * motion[1];
    place[2] += motion[2];
}
/// m ahead, m left, cos and sin of the turn to the left.
fn stands(place: &Place) -> Vec<u8> {
    floats([place[0], place[1], place[2].cos(), place[2].sin()])
}

#[derive(Clone, Copy)]
struct Places {
    /// In the block, and in the block that is drawn, which stays as it was until
    /// a moment is done.
    off: Place,
    off_drawn: Place,
    /// The car's way since the newest moment began.
    since: Place,
    /// The car of now in the frame of the kept look.
    kept: Place,
    /// Radians that the car has turned in the ring.
    turned: f64,
}
const START: Places = Places {
    off: [0.; 3],
    off_drawn: [0.; 3],
    since: [0.; 3],
    kept: [0.; 3],
    turned: 0.,
};
impl Places {
    fn go(&mut self, motion: Place) {
        for place in [
            &mut self.off,
            &mut self.off_drawn,
            &mut self.since,
            &mut self.kept,
        ] {
            on(place, motion);
        }
        self.turned += motion[2];
    }
}

/// Memory for what goes into the stages. Those of one kind are always the same
/// ones, with other numbers in them.
struct Held<B> {
    map: B,
    ring: B,
    road: B,
    seen: B,
    seen_nod: B,
    no_nod: B,
    flat: B,
    lens: B,
    cells: B,
    grid: B,
    anew: [B; 2],
    anew_road: B,
    look_off: B,
    look_far: B,
    to_read: [B; 2],
    eye: B,
    rays: B,
    off: B,
    off_road: B,
    weights: B,
    more: B,
    free: B,
    around: B,
    lamps: B,
    own: [B; 3],
    halves: [[B; 2]; 2],
    which: B,
    turn: B,
    there: B,
}

/// Which part of a look comes next.
const LOOK_PARTS: usize = 7;

pub struct View<C: Chip> {
    pub chip: C,
    conf: Conf,
    held: Held<C::Buffer>,
    at_x: Vec<f64>,
    at_y: Vec<f64>,
    lines_of_sight: Vec<[f64; 3]>,
    lens: Lens,
    at: Places,
    nodded: bool,
    looked: bool,
    drawable: bool,
    /// The part of the look in work.
    part: usize,
    /// Our own car as it was drawn last: from where and with which lamps.
    own_now: Option<([i64; 6], [f64; 3])>,
    lit: Option<[f64; 3]>,
}

impl<C: Chip> View<C> {
    pub fn new(mut chip: C, conf: &serde_json::Value) -> Result<Self, C::Error> {
        let conf: Conf =
            serde_json::from_value(conf.clone()).map_err(|error| Fault(error.to_string()))?;
        let rays = conf.rows * conf.cols;
        if conf.looks != 1
            || !conf.front
            || rays == 0
            || conf.nx < 2
            || conf.columns < 2
            || conf.first >= conf.nx
            || conf.own_rays == 0
            || conf.own_rays % 2 != 0
        {
            return Err(Fault("another kind of net".into()).into());
        }
        let half = conf.own_rays / 2;
        let own = chip.outputs("own")?;
        if own.len() != 2 {
            return Err(Fault("another kind of net".into()).into());
        }
        let c_look = conf.c_look;
        let mut new = |floats: usize| chip.allocate(floats * 4);
        let held = Held {
            map: new(conf.c * conf.nx * NY)?,
            ring: new(conf.c_ring * RING_H * RING_W)?,
            road: new(conf.c_road * conf.road_nx * ROAD_Y)?,
            seen: new(2 * CROP_W * CROP_H * conf.kept)?,
            seen_nod: new(2)?,
            no_nod: new(2)?,
            flat: new(2 * CROP_W * CROP_H)?,
            lens: new(12)?,
            cells: new(128 * 24)?,
            grid: new(32 * 512)?,
            anew: [new(4 * conf.nx * NY)?, new(4 * conf.nx * NY)?],
            anew_road: new(4)?,
            look_off: new(4)?,
            look_far: new(3 * RING_H * RING_W)?,
            to_read: [new(conf.columns)?, new((conf.nx - conf.first) * NY)?],
            eye: new(3)?,
            rays: new(3 * rays)?,
            off: new(4)?,
            off_road: new(4)?,
            weights: new(4 * rays)?,
            more: new(4 * rays)?,
            free: new(1)?,
            around: new(4 * rays)?,
            lamps: new(3)?,
            own: [new(3 * half)?, new(half)?, new(half)?],
            halves: [
                [new(half * c_look)?, new(half)?],
                [new(half * c_look)?, new(half)?],
            ],
            which: new(rays)?,
            turn: new(9)?,
            there: new(5)?,
        };
        let line = |x: f64, zero: f64| BEND * ((x - zero) * CELL / BEND).sinh();
        let f = focal();
        let mut view = Self {
            at_x: (0..conf.nx).map(|x| line(x as f64, conf.car_x)).collect(),
            at_y: (0..NY)
                .map(|y| line(y as f64, (NY - 1) as f64 / 2.))
                .collect(),
            lines_of_sight: (0..rays)
                .map(|i| {
                    let x = (i % conf.cols) as f64 + 0.5;
                    let y = (i / conf.cols) as f64 + 0.5;
                    [
                        1.,
                        (x / conf.cols as f64 - 0.5) * WIDTH as f64 / f,
                        (y / conf.rows as f64 - 0.5) * HEIGHT as f64 / f,
                    ]
                })
                .collect(),
            lens: Lens::new(USUAL, conf.wide),
            chip,
            held,
            conf,
            at: START,
            nodded: false,
            looked: false,
            drawable: false,
            part: LOOK_PARTS,
            own_now: None,
            lit: None,
        };
        view.put_lens()?;
        view.forget()?;
        Ok(view)
    }

    /// Pixels of a picture: rows, columns.
    pub fn size(&self) -> (usize, usize) {
        (4 * self.conf.rows, 4 * self.conf.cols)
    }
    /// Is there a whole moment to draw?
    pub fn drawable(&self) -> bool {
        self.drawable
    }

    fn run(&mut self, stage: &str, inputs: &[C::Buffer]) -> Result<Vec<C::Buffer>, C::Error> {
        for part in 0..self.chip.parts(stage)? {
            self.chip.run(stage, part, inputs)?;
        }
        self.chip.outputs(stage)
    }
    fn stage<const N: usize>(
        &mut self,
        stage: &str,
        inputs: &[C::Buffer],
    ) -> Result<[C::Buffer; N], C::Error> {
        self.run(stage, inputs)?
            .try_into()
            .map_err(|_| Fault(format!("stage {stage} has other results")).into())
    }

    /// `rpy`: openpilot's live calibration. From it, the first guess for each
    /// cell of the two pictures: log m from the camera to the road.
    pub fn calibrate(&mut self, rpy: [f64; 3]) -> Result<(), C::Error> {
        let moved = rpy
            .iter()
            .zip(self.lens.rpy)
            .fold(0., |most: f64, (a, b)| most.max((a - b).abs()));
        if moved < NEW_LENS || !rpy.iter().all(|x| x.is_finite()) {
            return Ok(());
        }
        self.lens = Lens::new(rpy, self.conf.wide);
        self.put_lens()
    }
    fn put_lens(&mut self) -> Result<(), C::Error> {
        let mut out = Vec::with_capacity(2 * CROP_W * CROP_H);
        for (j, k) in self.conf.crops.iter().enumerate() {
            for v in 0..CROP_H {
                for u in 0..CROP_W {
                    let u = (u as f64 + 0.5) * 512. / CROP_W as f64;
                    let v = (v as f64 + 0.5) * 256. / CROP_H as f64;
                    let d = [1., (u - k[0][2]) / k[0][0], (v - k[1][2]) / k[1][1]];
                    let [ahead, right, down] = if j == 0 { d } else { self.lens.truly(d) };
                    let (right, down) = (right / ahead, down / ahead);
                    let road = (CAMERA_UP / down.max(1e-3)).clamp(1., 40.);
                    out.push((road * (1. + right * right + down * down).sqrt()).ln());
                }
            }
        }
        self.chip.write(self.held.flat, &floats(out))?;
        let lens = self.lens.turned.into_iter().flatten().chain([
            self.lens.left,
            self.lens.down,
            self.lens.round / FLAT,
        ]);
        self.chip.write(self.held.lens, &floats(lens))
    }

    /// Nothing seen yet, and the car stands at the start.
    pub fn forget(&mut self) -> Result<(), C::Error> {
        let conf = &self.conf;
        for (buffer, floats) in [
            (self.held.map, conf.c * conf.nx * NY),
            (self.held.ring, conf.c_ring * RING_H * RING_W),
            (self.held.road, conf.c_road * conf.road_nx * ROAD_Y),
            (self.held.seen, 2 * CROP_W * CROP_H * conf.kept),
            (self.held.seen_nod, 2),
            (self.held.no_nod, 2),
        ] {
            self.chip.clear(buffer, floats * 4)?;
        }
        self.at = START;
        (self.nodded, self.looked, self.drawable) = (false, false, false);
        (self.own_now, self.lit, self.part) = (None, None, LOOK_PARTS);
        Ok(())
    }

    /// The car drove on. What the memory holds stays on the road.
    pub fn go(&mut self, motion: Place) {
        self.at.go(motion);
    }

    /// Can the pictures show this column of the block from where the car is?
    fn in_wedge(&self, x: usize, y: usize) -> bool {
        let [ahead, left, turn] = self.at.off;
        let (a, b) = (self.at_x[x] - ahead, self.at_y[y] - left);
        let (s, k) = turn.sin_cos();
        let (ahead, left) = (k * a + s * b, k * b - s * a);
        ahead > 0.5 && left.abs() < 37_f64.to_radians().tan() * ahead + SEEN_SIDE
    }

    /// The columns of the block for `lift`, the last one stands for all that
    /// nobody sees, and for each of the block's columns from row `first` on its
    /// number among them.
    fn to_read(&self) -> [Vec<u8>; 2] {
        let most = self.conf.columns;
        let mut seen: Vec<usize> = (0..self.conf.nx * NY)
            .filter(|i| self.in_wedge(i / NY, i % NY))
            .collect();
        if seen.len() >= most {
            // The nearest.
            let far = |i: &usize| {
                (self.at_x[i / NY] - self.at.off[0]).hypot(self.at_y[i % NY] - self.at.off[1])
            };
            seen.sort_by(|a, b| far(a).total_cmp(&far(b)));
            seen.truncate(most - 1);
        }
        let mut which = vec![most - 1; self.conf.nx * NY];
        for (number, &column) in seen.iter().enumerate() {
            which[column] = number;
        }
        seen.resize(most, 0); // column 0 is behind the car
        [
            numbers(seen),
            numbers(which.into_iter().skip(self.conf.first * NY)),
        ]
    }

    /// Lays the block and the road anew under the car.
    fn anew(&mut self) -> Result<(), C::Error> {
        let (nx, off) = (self.conf.nx, self.at.off);
        let (s, k) = off[2].sin_cos();
        let (w, h) = ((NY - 1) as f64, (nx - 1) as f64);
        let (mut places, mut weights) = (vec![0; 4 * nx * NY], vec![0.; 4 * nx * NY]);
        for i in 0..nx * NY {
            let (x, y) = (self.at_x[i / NY], self.at_y[i % NY]);
            let a = cell(off[0] + k * x - s * y, self.conf.car_x);
            let b = cell(off[1] + s * x + k * y, w / 2.);
            let inside = a > -0.5 && a < h + 0.5 && b > -0.5 && b < w + 0.5;
            // Nothing lies outside.
            let edge = (1. + a.min(h - a)).clamp(0., 1.) * (1. + b.min(w - b)).clamp(0., 1.);
            let (column, row) = (b.clamp(0., w), a.clamp(0., h));
            let (c0, r0) = (column.floor(), row.floor());
            for q in 0..2 {
                for p in 0..2 {
                    let at = (2 * q + p) * nx * NY + i;
                    let (c, r) = ((c0 + p as f64).min(w), (r0 + q as f64).min(h));
                    places[at] = r as usize * NY + c as usize;
                    let across = if p == 1 {
                        column - c0
                    } else {
                        1. - column + c0
                    };
                    let along = if q == 1 { row - r0 } else { 1. - row + r0 };
                    weights[at] = if inside { across * along * edge } else { 0. };
                }
            }
        }
        self.chip.write(self.held.anew[0], &numbers(places))?;
        self.chip.write(self.held.anew[1], &floats(weights))?;
        let inputs = [self.held.map, self.held.anew[0], self.held.anew[1]];
        let [map] = self.stage("anew", &inputs)?;
        self.chip
            .copy(map, self.held.map, self.conf.c * nx * NY * 4)?;
        self.chip.write(self.held.anew_road, &stands(&off))?;
        let [road] = self.stage("anew_road", &[self.held.road, self.held.anew_road])?;
        let bytes = self.conf.c_road * self.conf.road_nx * ROAD_Y * 4;
        self.chip.copy(road, self.held.road, bytes)?;
        self.at.off = [0.; 3];
        Ok(())
    }

    /// The vision features of the frame up to which the car has moved: cells
    /// [128, 24] and grid [32, 512], as bytes of f32. `look_on` does the work.
    pub fn look(&mut self, cells: &[u8], grid: &[u8]) -> Result<(), C::Error> {
        self.chip.write(self.held.cells, cells)?;
        self.chip.write(self.held.grid, grid)?;
        self.part = 0;
        Ok(())
    }

    /// The next part of the look. Between two the car may move on and pictures
    /// may be drawn. Was it the last?
    pub fn look_on(&mut self) -> Result<bool, C::Error> {
        let nod = if self.nodded {
            self.chip.outputs("nods")?[0]
        } else {
            self.held.no_nod
        };
        let (off, lens) = (self.held.look_off, self.held.lens);
        match self.part {
            0 => {
                self.at.since = [0.; 3];
                let at = self.at.off;
                if at[0].hypot(at[1]) > NEW_BLOCK_M
                    || at[0] < -NEW_BLOCK_BACK
                    || at[2].abs() > NEW_BLOCK_TURN
                {
                    self.anew()?;
                }
                self.chip.write(off, &stands(&self.at.off))?;
                self.chip.write(self.held.look_far, &self.ring_places())?;
                // Now: the car drives on while the parts wait for their turn.
                for (buffer, bytes) in self.held.to_read.into_iter().zip(self.to_read()) {
                    self.chip.write(buffer, &bytes)?;
                }
                let q: [_; 1] = self.stage("eyes_8", &[self.held.cells, self.held.grid])?;
                self.run("eyes_16", &q)?;
            }
            1 => {
                let q = self.chip.outputs("eyes_16")?;
                let q = self.run("eyes_32", &q)?;
                self.run("eyes_64", &q)?;
            }
            2 => {
                let [eyes] = self.results("eyes_64")?;
                let [q, seen] = self.stage("after", &[eyes, self.held.flat])?;
                let [nod] = self.stage("nods", &[seen])?;
                self.nodded = true;
                let kept = [q, seen, nod, self.held.seen, self.held.seen_nod];
                self.run("keep_look", &kept)?;
                self.at.kept = self.at.since;
                self.looked = true;
            }
            3 => {
                let [q, _] = self.results("after")?;
                let [columns, which] = self.held.to_read;
                self.run("lift", &[q, off, lens, nod, columns, which])?;
            }
            4 => {
                let [new, sees] = self.results("lift")?;
                self.run("keep", &[self.held.map, new, sees])?;
            }
            5 => {
                let [q, _] = self.results("after")?;
                let ring = [self.held.ring, q, self.held.look_far, lens, nod];
                self.run("around", &ring)?;
                self.run("lay", &[self.held.road, q, off, lens, nod])?;
            }
            6 => {
                self.run("think", &[self.held.map])?;
                self.at.off_drawn = self.at.off;
                self.drawable = true;
            }
            _ => return Err(Fault("nothing to look at".into()).into()),
        }
        self.part += 1;
        Ok(self.part == LOOK_PARTS)
    }

    /// What a stage gave when it ran last.
    fn results<const N: usize>(&self, stage: &str) -> Result<[C::Buffer; N], C::Error> {
        self.chip
            .outputs(stage)?
            .try_into()
            .map_err(|_| Fault(format!("stage {stage} has other results")).into())
    }

    /// The places of the ring's cells around the car, [3, cells], m.
    fn ring_places(&self) -> Vec<u8> {
        let mut out = vec![0.; 3 * RING_H * RING_W];
        let (x, rest) = out.split_at_mut(RING_H * RING_W);
        let (y, z) = rest.split_at_mut(RING_H * RING_W);
        for i in 0..RING_H * RING_W {
            let around = (((i % RING_W) as f64 + 0.5) * 2.5 - 180.).to_radians() - self.at.turned;
            let up = (((i / RING_W) as f64 + 0.5) * 2.5 - 12.).to_radians();
            x[i] = 400. * up.cos() * around.cos();
            y[i] = 400. * up.cos() * around.sin();
            z[i] = 400. * up.sin();
        }
        floats(out)
    }

    /// `back`: the car's way from now to where the picture shows it. `lamps` of
    /// our own car: brake, left, right blinker, 0 or 1. The picture, `size()` x 4
    /// bytes: colour, and how much our own car covers.
    pub fn draw(
        &mut self,
        eye: [f64; 3],
        look_at: [f64; 3],
        lamps: [f64; 3],
        back: Place,
    ) -> Result<&[u8], C::Error> {
        if !self.drawable || !self.looked {
            return Err(Fault("nothing to draw".into()).into());
        }
        let now = self.at;
        self.at.go(back);
        let picture = self.draw_here(eye, look_at, lamps);
        self.at = now;
        let (rows, columns) = self.size();
        self.chip.read(picture?, rows * columns * 4)
    }

    fn draw_here(
        &mut self,
        eye: [f64; 3],
        look_at: [f64; 3],
        lamps: [f64; 3],
    ) -> Result<C::Buffer, C::Error> {
        let axes = axes(eye, look_at);
        let n = self.lines_of_sight.len();
        let rays: Vec<[f64; 3]> = self
            .lines_of_sight
            .iter()
            .map(|l| std::array::from_fn(|k| (0..3).map(|j| l[j] * axes[j][k]).sum()))
            .collect();
        // m from our car.
        let out = norm(std::array::from_fn(|k| {
            eye[k] - eye[k].clamp(self.conf.car[0][k], self.conf.car[1][k])
        }));
        let (mut around, mut weights) = (vec![0; 4 * n], vec![0.; 4 * n]);
        let mut more = vec![eye[2] / 5.; 4 * n];
        for (i, d) in rays.iter().enumerate() {
            let length = norm(*d);
            let e = d.map(|x| x / length);
            for (k, e) in e.iter().enumerate() {
                more[k * n + i] = *e;
            }
            let x = (e[1].atan2(e[0]) + self.at.turned) / (2. * PI) * RING_W as f64
                + (RING_W - 1) as f64 / 2.;
            let y = (e[2].clamp(-1., 1.).asin().to_degrees() + 12.) / 2.5 - 0.5;
            let y = y.clamp(0., (RING_H - 1) as f64);
            let (a, b) = (x.floor(), y.floor());
            for q in 0..2 {
                for p in 0..2 {
                    let at = (2 * q + p) * n + i;
                    let row = (b as usize + q).min(RING_H - 1);
                    let column = (a + p as f64).rem_euclid(RING_W as f64) as usize;
                    around[at] = row * RING_W + column;
                    weights[at] = (if p == 1 { x - a } else { 1. - x + a })
                        * (if q == 1 { y - b } else { 1. - y + b });
                }
            }
        }
        let free = if out > 15.5 {
            self.conf.far_clear
        } else {
            out - 2.5
        };
        let h = &self.held;
        let (off_drawn, off_now) = (stands(&self.at.off_drawn), stands(&self.at.off));
        for (buffer, bytes) in [
            (h.eye, floats(eye)),
            (h.rays, floats(rays.iter().flatten().copied())),
            (h.off, off_drawn),
            (h.off_road, off_now),
            (h.weights, floats(weights)),
            (h.more, floats(more)),
            (h.free, floats([free])),
            (h.around, numbers(around)),
        ] {
            self.chip.write(buffer, &bytes)?;
        }
        let (eye_, d, off, ring) = (h.eye, h.rays, h.off, h.ring);
        let (lens, road, off_road) = (h.lens, h.road, h.off_road);
        let (around, weights, more, free) = (h.around, h.weights, h.more, h.free);
        let [look, solid] = self.results("think")?;
        let [k, full, depth] = self.stage("solid", &[solid, eye_, d, off, free])?;
        self.own(eye, look_at, lamps, &rays, out)?;
        let [march] = self.stage("march", &[look, k, eye_, d, off])?;
        let [[own, cover], [own_2, cover_2]] = self.held.halves;
        let which = self.held.which;
        let [x, cover] = self.stage(
            "join",
            &[
                march, full, depth, own, cover, own_2, cover_2, which, ring, around, weights, more,
            ],
        )?;
        let [x] = self.stage("body", &[x])?;
        // In the source's order: one line for each axis of the car's frame.
        let turn = floats((0..3).flat_map(|k| axes.map(|axis| axis[k])));
        self.chip.write(self.held.turn, &turn)?;
        let turn = self.held.turn;
        let [rays, t, near] = self.stage("aim", &[eye_, turn, depth])?;
        let [a, b, c] = self.at.kept;
        self.chip
            .write(self.held.there, &floats([a, b, c.cos(), c.sin(), 1.]))?;
        let kept = [self.held.seen, self.held.seen_nod, self.held.there];
        let [total, sure, colour] =
            self.stage("look_up", &[kept[0], kept[1], kept[2], eye_, rays, t, lens])?;
        let told: [_; 3] = self.stage("tell", &[near, cover, total, sure, colour])?;
        let [x, mixed] = self.stage(
            "up_1",
            &[
                x, road, eye_, turn, off_road, depth, cover, near, told[0], told[1], told[2],
            ],
        )?;
        let [picture] = self.stage("up_2", &[cover, x, mixed])?;
        Ok(picture)
    }

    /// Our own car. It looks the same as long as nothing turns.
    fn own(
        &mut self,
        eye: [f64; 3],
        look_at: [f64; 3],
        lamps: [f64; 3],
        rays: &[[f64; 3]],
        out: f64,
    ) -> Result<(), C::Error> {
        let mm = |x: f64| (x * 1e3).round_ties_even() as i64;
        let from = std::array::from_fn(|i| mm(if i < 3 { eye[i] } else { look_at[i - 3] }));
        if self.own_now == Some((from, lamps)) {
            return Ok(());
        }
        // Where each ray goes into the block of our own car, and how far it is
        // from place to place in it. 0: the ray does not meet it.
        let ways: Vec<(f64, f64)> = rays
            .iter()
            .map(|d| {
                let (mut start, mut end) = (f64::NEG_INFINITY, f64::INFINITY);
                for k in 0..3 {
                    let d = if d[k].abs() < 1e-6 { 1e-6 } else { d[k] };
                    let [p, q] = self.conf.own_box.map(|corner| (corner[k] - eye[k]) / d);
                    (start, end) = (start.max(p.min(q)), end.min(p.max(q)));
                }
                let start = start.max(0.3);
                let step = if out > 1.5 {
                    (end - start).max(0.) / OWN_STEPS
                } else {
                    0.
                };
                (start, step)
            })
            .collect();
        let most = self.conf.own_rays;
        let mut theirs: Vec<usize> = (0..ways.len())
            .filter(|&i| ways[i].1 != 0.)
            .take(most)
            .collect();
        let mut which = vec![most; ways.len()];
        for (number, &ray) in theirs.iter().enumerate() {
            which[ray] = number;
        }
        if theirs.is_empty() {
            theirs.push(0);
        }
        let theirs: Vec<usize> = theirs.into_iter().cycle().take(most).collect();
        if self.lit != Some(lamps) {
            self.lit = None;
            self.chip.write(self.held.lamps, &floats(lamps))?;
            self.run("paint", &[self.held.lamps])?;
            self.lit = Some(lamps);
        }
        self.own_now = None;
        let [paint] = self.results("paint")?;
        // Each half is short enough for the gap between two of the driving
        // model's frames.
        for (half, kept) in theirs.chunks_exact(most / 2).zip(self.held.halves) {
            let [d, start, step] = self.held.own;
            self.chip
                .write(d, &floats(half.iter().flat_map(|&i| rays[i])))?;
            self.chip
                .write(start, &floats(half.iter().map(|&i| ways[i].0)))?;
            self.chip
                .write(step, &floats(half.iter().map(|&i| ways[i].1)))?;
            let own: [_; 2] = self.stage("own", &[paint, self.held.eye, d, start, step])?;
            let rays = most / 2;
            for (from, (to, floats)) in own
                .into_iter()
                .zip(kept.into_iter().zip([rays * self.conf.c_look, rays]))
            {
                self.chip.copy(from, to, floats * 4)?;
            }
        }
        self.chip.write(self.held.which, &numbers(which))?;
        self.own_now = Some((from, lamps));
        Ok(())
    }

    /// Runs everything once, then forgets: what memory it takes it takes now.
    pub fn warm_up(&mut self) -> Result<(), C::Error> {
        self.go([7., 0., 0.]);
        self.look(&[0; 128 * 24 * 4], &[0; 32 * 512 * 4])?;
        while !self.look_on()? {}
        let (eye, look_at) = swung(0., EYE[2]);
        self.draw(eye, look_at, [0.; 3], [0.; 3])?;
        self.forget()
    }
}
