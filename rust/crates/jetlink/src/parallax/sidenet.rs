//! Port of `parallax/vision/sidenet.py`: the newest history slot's own side net. Four convolutions on
//! three wide pictures give the head a root term and the slot's 95 look cells.
//!
//! The thread that waits for the Jetson must not spend its frame on it. `Work::thread` runs it on the
//! little cores. Frame f is sent in frame f and answered in frame f + 1, whose forecast
//! reads frame f. Without an answer in time the head reads the last one for up to four frames.
use super::{
    head::{softmax_in_place, take_linear, take_norm, LayerNorm, Linear},
    npz::NpyArray,
    side::{conv_into, read, silu, Layer},
};
use std::{
    collections::HashMap,
    sync::mpsc::{sync_channel, Receiver, SyncSender, TryRecvError},
};

const PICTURE: usize = super::WIDE_WORDS * 2;
const WIDTH: usize = 64;
const CELLS: usize = 10 * 38;
pub(super) const ROOT: usize = 96;
/// The root term, then 28 learned columns of each look cell.
pub(super) const ANSWER: usize = ROOT + 95 * 28;

pub(super) struct Net {
    layers: [Layer; 4],
    norm: LayerNorm,
    hidden: Linear,
    position: Vec<f32>,
    score: Linear,
    out_norm: LayerNorm,
    out: Linear,
    root: Linear,
    cell: Linear,
    slot: Vec<f32>,
}

#[derive(Default)]
struct Buffers {
    input: Vec<f32>,
    maps: [Vec<f32>; 4],
}

impl Net {
    pub(super) fn load_from_map(map: &HashMap<String, NpyArray>) -> Result<Self, String> {
        let layer =
            |index: usize, shape| Layer::load(map, &format!("side_new.enc.net.{index}"), shape);
        Ok(Self {
            layers: [
                layer(0, [3, 32, 5])?,
                layer(2, [32, 48, 3])?,
                layer(4, [48, 64, 3])?,
                layer(6, [64, 64, 3])?,
            ],
            norm: take_norm(map, "side_new.read.inp.0", WIDTH)?,
            hidden: take_linear(map, "side_new.read.inp.1", WIDTH, WIDTH, true)?,
            position: read(map, "side_new.read.where", &[1, 1, CELLS, WIDTH])?,
            score: take_linear(map, "side_new.read.score", 8, WIDTH, true)?,
            out_norm: take_norm(map, "side_new.read.out.0", 640)?,
            out: take_linear(map, "side_new.read.out.1", 256, 640, true)?,
            root: take_linear(map, "side_new.root", ROOT, 256, false)?,
            cell: take_linear(map, "side_new.cell", 28, WIDTH, true)?,
            slot: read(map, "side_new.slot", &[1, 1, 1, 28])?,
        })
    }

    /// Three 80×304 pictures, now, 0.5 seconds ago and 0.2 seconds ago.
    fn answer(&self, pictures: &[u8], buffers: &mut Buffers) -> Vec<f32> {
        buffers.input.resize(3 * PICTURE, 0.);
        for (time, frame) in pictures.chunks_exact(PICTURE).enumerate() {
            for (dst, &pixel) in buffers.input.chunks_exact_mut(3).zip(frame) {
                dst[time] = (f32::from(pixel) - 64.) / 64.;
            }
        }
        let [a, b, c, cells] = &mut buffers.maps;
        conv_into::<3, 32, 5, 2>(&buffers.input, [1, 80, 304], &self.layers[0], true, a);
        conv_into::<32, 48, 3, 2>(a, [1, 40, 152], &self.layers[1], true, b);
        conv_into::<48, 64, 3, 2>(b, [1, 20, 76], &self.layers[2], true, c);
        conv_into::<64, 64, 3, 1>(c, [1, 10, 38], &self.layers[3], true, cells);
        let mut summary = [0.; 640];
        {
            let mut values = vec![0.; CELLS * WIDTH];
            let mut scores = [[0.; CELLS]; 8];
            for (i, (cell, value)) in cells
                .chunks_exact(WIDTH)
                .zip(values.chunks_exact_mut(WIDTH))
                .enumerate()
            {
                let mut unit = [0.; WIDTH];
                self.norm.apply_vec(cell, &mut unit);
                self.hidden.apply_vec(&unit, value);
                for (v, p) in value.iter_mut().zip(&self.position[i * WIDTH..]) {
                    *v += p;
                }
                silu(value);
                let mut score = [0.; 8];
                self.score.apply_vec(value, &mut score);
                for (row, s) in scores.iter_mut().zip(score) {
                    row[i] = s;
                }
            }
            let (weighted, peak) = summary.split_at_mut(8 * WIDTH);
            for (scores, dst) in scores.iter_mut().zip(weighted.chunks_exact_mut(WIDTH)) {
                softmax_in_place(scores);
                for (&s, value) in scores.iter().zip(values.chunks_exact(WIDTH)) {
                    for (d, v) in dst.iter_mut().zip(value) {
                        *d += s * v;
                    }
                }
            }
            peak.fill(f32::NEG_INFINITY);
            for (i, value) in values.chunks_exact(WIDTH).enumerate() {
                let half = (i % 38) / 19;
                for (p, v) in peak[half * WIDTH..].iter_mut().zip(value) {
                    *p = p.max(*v);
                }
            }
        }
        let mut unit = [0.; 640];
        self.out_norm.apply_vec(&summary, &mut unit);
        let mut hidden = [0.; 256];
        self.out.apply_vec(&unit, &mut hidden);
        silu(&mut hidden);
        let mut answer = vec![0.; ANSWER];
        let (root, look) = answer.split_at_mut(ROOT);
        self.root.apply_vec(&hidden, root);

        // The look cells are the 2x2 means of the 10x38 map.
        for (i, dst) in look.chunks_exact_mut(28).enumerate() {
            let (row, col) = (i / 19, i % 19);
            let mut mean = [0.; WIDTH];
            for (dy, dx) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                let first = ((2 * row + dy) * 38 + 2 * col + dx) * WIDTH;
                for (m, v) in mean.iter_mut().zip(&cells[first..first + WIDTH]) {
                    *m += v / 4.;
                }
            }
            self.cell.apply_vec(&mean, dst);
            for (v, s) in dst.iter_mut().zip(&self.slot) {
                *v += s;
            }
        }
        answer
    }
}

pub(super) struct Answer {
    pub frame: u64,
    pub look: Vec<f32>,
}

type Request = (u64, Vec<u8>);

fn compute((frame, pictures): Request, buffers: &mut Buffers) -> Result<Answer, String> {
    if pictures.len() != 3 * PICTURE {
        return Err("invalid side picture size".into());
    }
    let look = super::assets()?.side_net.answer(&pictures, buffers);
    if !look.iter().all(|v| v.is_finite()) {
        return Err("non-finite side view".into());
    }
    Ok(Answer { frame, look })
}

enum Runs {
    Inline(Box<Buffers>, Option<Answer>),
    /// Dropping the sender ends the thread.
    Thread(SyncSender<Request>, Receiver<Result<Answer, String>>),
}

pub(super) struct Work {
    runs: Runs,
    waiting: bool,
    stale: bool,
}

impl Work {
    pub(super) fn inline() -> Self {
        Self {
            runs: Runs::Inline(Box::default(), None),
            waiting: false,
            stale: false,
        }
    }

    pub(super) fn thread() -> std::io::Result<Self> {
        let (requests, inbox) = sync_channel::<Request>(1);
        let (outbox, answers) = sync_channel(1);
        std::thread::Builder::new()
            .name("parallax-side".into())
            .spawn(move || {
                background();
                let mut buffers = Buffers::default();
                while let Ok(request) = inbox.recv() {
                    if outbox.send(compute(request, &mut buffers)).is_err() {
                        break;
                    }
                }
            })?;
        Ok(Self {
            runs: Runs::Thread(requests, answers),
            waiting: false,
            stale: false,
        })
    }

    pub(super) fn free(&self) -> bool {
        !self.waiting
    }

    pub(super) fn enqueue(&mut self, frame: u64, pictures: Vec<u8>) -> Result<(), String> {
        match &mut self.runs {
            Runs::Inline(buffers, answer) => *answer = Some(compute((frame, pictures), buffers)?),
            Runs::Thread(requests, _) => requests
                .try_send((frame, pictures))
                .map_err(|_| "Parallax side net stopped".to_owned())?,
        }
        self.waiting = true;
        self.stale = false;
        Ok(())
    }

    /// Never waits.
    pub(super) fn collect(&mut self) -> Result<Option<Answer>, String> {
        let answer = match &mut self.runs {
            Runs::Inline(_, answer) => answer.take().map(Ok),
            Runs::Thread(_, answers) => match answers.try_recv() {
                Ok(answer) => Some(answer),
                Err(TryRecvError::Empty) => None,
                Err(TryRecvError::Disconnected) => {
                    return Err("Parallax side net stopped".to_owned())
                }
            },
        };
        if answer.is_some() {
            self.waiting = false;
        }
        answer.transpose().map(|a| a.filter(|_| !self.stale))
    }

    /// A new history: the answer still on its way belongs to the old one.
    pub(super) fn discard(&mut self) {
        self.stale = true;
    }
}

/// The driving thread is realtime on one core and a new thread inherits both.
fn background() {
    #[cfg(target_os = "linux")]
    {
        if let Err(error) = crate::platform::scheduler(None) {
            eprintln!("Parallax side net scheduler: {error}");
        }
        let mut cores = rustix::thread::CpuSet::new();
        (0..4).for_each(|core| cores.set(core));
        if let Err(error) = rustix::thread::sched_setaffinity(None, &cores) {
            eprintln!("Parallax side net affinity: {error}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pictures(seed: usize) -> Vec<u8> {
        (0..3 * PICTURE)
            .map(|i| ((i * 13 + i / 23 + 17 * (i / 6400) + 7 * seed) % 256) as u8)
            .collect()
    }

    #[test]
    fn answer_matches_numpy_v444() {
        let answer = compute((7, pictures(0)), &mut Buffers::default()).unwrap();
        assert_eq!((answer.frame, answer.look.len()), (7, ANSWER));
        // vision/sidenet.py SideNet on the same pictures, every 88th value.
        let expected = [
            -4.16997433,
            -0.296409309,
            -0.661646426,
            -0.0315611996,
            0.367189586,
            -0.141852334,
            -0.336621851,
            -0.426103711,
            -0.445037246,
            -0.981120765,
            0.00521226414,
            0.383512706,
            -0.0598366931,
            -0.392758965,
            -0.320083797,
            -0.394034237,
            -0.822024941,
            -0.0896754712,
            0.273739904,
            0.0004587695,
            -0.338972747,
            -0.473488688,
            -0.448930502,
            -0.818291426,
            0.041560147,
            0.188126534,
            -0.0451970659,
            -0.386901379,
            -0.278786004,
            -0.376572251,
            -0.835729003,
            0.00940313656,
        ];
        for (i, (value, reference)) in answer.look.iter().step_by(88).zip(expected).enumerate() {
            assert!((value - reference).abs() < 2e-4, "{i}: {value} {reference}");
        }
        assert!(compute((7, vec![0; 100]), &mut Buffers::default()).is_err());
    }

    #[test]
    fn thread_gives_the_same_answers_and_drops_those_of_an_old_history() {
        let mut work = Work::thread().unwrap();
        let wait = |work: &mut Work| loop {
            let answer = work.collect().unwrap();
            if work.free() {
                return answer;
            }
            std::thread::yield_now();
        };
        for frame in 0..3 {
            assert!(work.free() && work.collect().unwrap().is_none());
            work.enqueue(frame, pictures(frame as usize)).unwrap();
            assert!(!work.free());
            let answer = wait(&mut work).unwrap();
            let reference =
                compute((frame, pictures(frame as usize)), &mut Buffers::default()).unwrap();
            assert_eq!(answer.frame, frame);
            assert_eq!(answer.look, reference.look);
        }
        work.enqueue(3, pictures(3)).unwrap();
        work.discard();
        assert!(wait(&mut work).is_none());
        work.enqueue(4, pictures(4)).unwrap();
        assert_eq!(wait(&mut work).unwrap().frame, 4);
    }
}
