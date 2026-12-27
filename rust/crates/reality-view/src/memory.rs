//! Shared memory between modeld (`Features`), realityviewd and the screen
//! (`Pictures`). No one waits for another: the newest wins. The files stay when
//! a process ends, so that the others keep their hold on them.
use crate::{
    monotonic,
    pose::{EYE, HEIGHT, WIDTH},
};
use std::{
    fs::{File, OpenOptions},
    io::{self, ErrorKind},
    ops::Range,
    os::unix::fs::FileExt,
    path::{Path, PathBuf},
    time::Duration,
};

/// The vision features in the head's input row (context/indexes.py
/// `FRAME_LAYOUT`): the narrow and the wide camera's cells.
pub const CELLS: Range<usize> = 18456..21528;
pub const GRID: Range<usize> = 2066..18450;
const N_CELLS: usize = CELLS.end - CELLS.start;
const N_GRID: usize = GRID.end - GRID.start;
/// Bytes of one frame's features: the cells, then the grid.
pub const FEATURE_BYTES: usize = (N_CELLS + N_GRID) * 4;
/// Where the grid begins in them.
pub const GRID_AT: usize = N_CELLS * 4;
/// Bytes.
const HEAD: u64 = 64;
const PICTURE: usize = HEIGHT * WIDTH * 4;

pub fn folder() -> PathBuf {
    let shared = Path::new("/dev/shm");
    if shared.is_dir() {
        shared
    } else {
        Path::new("/tmp")
    }
    .into()
}

fn shared(folder: &Path, name: &str, size: u64) -> io::Result<File> {
    let path = folder.join(format!("{name}.{size}"));
    if !path.exists() {
        // Another process may be faster: all must hold the same file.
        let new = folder.join(format!("{name}.{size}.{}", std::process::id()));
        File::create(&new)?.set_len(size)?;
        let linked = std::fs::hard_link(&new, &path);
        std::fs::remove_file(&new)?;
        match linked {
            Err(error) if error.kind() != ErrorKind::AlreadyExists => return Err(error),
            _ => {}
        }
    }
    let file = OpenOptions::new().read(true).write(true).open(path)?;
    if file.metadata()?.len() != size {
        return Err(io::Error::other("shared memory of another size"));
    }
    Ok(file)
}

fn read_words<const N: usize>(file: &File, at: u64) -> io::Result<[[u8; 8]; N]> {
    let mut words = [[0; 8]; N];
    file.read_exact_at(words.as_flattened_mut(), at)?;
    Ok(words)
}
fn write_floats(file: &File, values: &[f64], at: u64) -> io::Result<()> {
    let bytes: Vec<u8> = values.iter().flat_map(|v| v.to_le_bytes()).collect();
    file.write_all_at(&bytes, at)
}

/// The vision features of modeld's newest frame.
pub struct Features {
    file: File,
    bytes: Vec<u8>,
}

impl Features {
    pub fn open(folder: &Path) -> io::Result<Self> {
        Ok(Self {
            file: shared(folder, "reality_view_features", HEAD + FEATURE_BYTES as u64)?,
            bytes: Vec::new(),
        })
    }

    /// `row`: of the big model, whole.
    pub fn write(&mut self, row: &[f32], frame: i64) -> io::Result<()> {
        let (Some(cells), Some(grid)) = (row.get(CELLS), row.get(GRID)) else {
            return Err(io::Error::other("a row without vision features"));
        };
        self.bytes.clear();
        self.bytes
            .extend(cells.iter().chain(grid).flat_map(|x| x.to_le_bytes()));
        let [started] = read_words(&self.file, 0)?.map(i64::from_le_bytes);
        let started = started.wrapping_add(1).to_le_bytes();
        self.file.write_all_at(&started, 0)?;
        self.file.write_all_at(&self.bytes, HEAD)?;
        self.file.write_all_at(&frame.to_le_bytes(), 16)?;
        self.file.write_all_at(&started, 8)
    }

    pub fn frame(&self) -> io::Result<i64> {
        Ok(i64::from_le_bytes(read_words::<1>(&self.file, 16)?[0]))
    }

    /// The features of this frame, or nothing when they are not there.
    fn read(&mut self, frame: i64) -> io::Result<bool> {
        let [_, done, now] = read_words(&self.file, 0)?.map(i64::from_le_bytes);
        if now != frame {
            return Ok(false);
        }
        self.bytes.resize(FEATURE_BYTES, 0);
        self.file.read_exact_at(&mut self.bytes, HEAD)?;
        // Else it was written while we read.
        Ok(i64::from_le_bytes(read_words::<1>(&self.file, 0)?[0]) == done)
    }

    /// modeld's newest frame and its features. When modeld is just writing them,
    /// a little later.
    pub fn newest(&mut self) -> io::Result<(i64, Option<&[u8]>)> {
        let mut frame = 0;
        for _ in 0..20 {
            frame = self.frame()?;
            if self.read(frame)? {
                return Ok((frame, Some(&self.bytes)));
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        Ok((frame, None))
    }
}

/// s: the picture shows the car where it was so long ago. The street there has
/// been seen from closer by since then: it is sharper, and the world jumps less
/// when a new look comes. The path, the lamps and the turning of the view are of
/// that time too, or they do not fit the street.
pub const BEHIND: f64 = 1.6;

/// What the screen wants to see.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wish {
    /// Radians that the camera is swung around the car to the left.
    pub angle: f64,
    /// m over the road.
    pub height: f64,
    /// The lamps of our own car, 1: lit. Brake, left, right.
    pub lamps: [f64; 3],
}
impl Default for Wish {
    fn default() -> Self {
        Self {
            angle: 0.,
            height: EYE[2],
            lamps: [0.; 3],
        }
    }
}

/// Of a picture that is there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Newest {
    pub number: u64,
    pub angle: f64,
    pub height: f64,
    pub rows: usize,
    pub columns: usize,
    /// The frame of modeld that it shows.
    pub frame: i64,
    /// s since it was drawn.
    pub age: f64,
}

/// Two pictures in turn, and what the screen asks for.
pub struct Pictures {
    /// Number, time, both angles and heights, rows, columns, both frames in the
    /// first 128 bytes; the wish in the next 64; then the pictures.
    file: File,
}

impl Pictures {
    pub fn open(folder: &Path) -> io::Result<Self> {
        let size = 3 * HEAD + 2 * PICTURE as u64;
        Ok(Self {
            file: shared(folder, "reality_view_pictures", size)?,
        })
    }

    // realityviewd
    pub fn clear(&self) -> io::Result<()> {
        self.file.write_all_at(&[0; 2 * HEAD as usize], 0)
    }

    /// `picture`: colour, and how much our own car covers. `frame`: of modeld,
    /// when the car was where the picture shows it.
    pub fn write(&self, picture: &[u8], wish: &Wish, frame: i64) -> io::Result<()> {
        if picture.len() != PICTURE {
            return Err(io::Error::other("a picture of another size"));
        }
        let [number] = read_words(&self.file, 0)?.map(f64::from_le_bytes);
        let number = number + 1.;
        let k = number as u64 % 2;
        write_floats(&self.file, &[HEIGHT as f64, WIDTH as f64], 48)?;
        self.file
            .write_all_at(picture, 3 * HEAD + k * PICTURE as u64)?;
        write_floats(&self.file, &[wish.angle, wish.height], 16 + 16 * k)?;
        write_floats(&self.file, &[frame as f64], 64 + 8 * k)?;
        write_floats(&self.file, &[monotonic()], 8)?;
        write_floats(&self.file, &[number], 0)
    }

    /// What the screen wants, or nothing when no screen shows the view.
    pub fn wished(&self) -> io::Result<Option<Wish>> {
        let [time, angle, height, brake, left, right] =
            read_words(&self.file, 2 * HEAD)?.map(f64::from_le_bytes);
        let wish = Wish {
            angle,
            height,
            lamps: [brake, left, right],
        };
        let sound = [angle, height, brake, left, right]
            .iter()
            .all(|x| x.is_finite());
        Ok((sound && monotonic() - time < 1.).then_some(wish))
    }

    // the screen
    pub fn ask(&self, wish: &Wish) -> io::Result<()> {
        let [brake, left, right] = wish.lamps;
        let values = [wish.angle, wish.height, brake, left, right];
        write_floats(&self.file, &values, 2 * HEAD + 8)?;
        write_floats(&self.file, &[monotonic()], 2 * HEAD)
    }

    pub fn newest(&self) -> io::Result<Option<Newest>> {
        let head: [f64; 10] = read_words(&self.file, 0)?.map(f64::from_le_bytes);
        let number = head[0] as u64;
        if number == 0 {
            return Ok(None);
        }
        let k = (number % 2) as usize;
        let (rows, columns) = (head[6] as usize, head[7] as usize);
        if (rows, columns) != (HEIGHT, WIDTH) {
            return Ok(None);
        }
        Ok(Some(Newest {
            number,
            angle: head[2 + 2 * k],
            height: head[3 + 2 * k],
            rows,
            columns,
            frame: head[8 + k] as i64,
            age: monotonic() - head[1],
        }))
    }

    /// The pixels of that picture: RGB and how much our own car covers.
    pub fn read(&self, newest: &Newest, pixels: &mut Vec<u8>) -> io::Result<()> {
        pixels.resize(PICTURE, 0);
        let at = 3 * HEAD + newest.number % 2 * PICTURE as u64;
        self.file.read_exact_at(pixels, at)
    }
}

/// `[rows, columns, 4]` -> `[HEIGHT, WIDTH, 4]`, smooth. Here it is done once for
/// a picture, and not by the screen in each of its frames.
pub fn enlarged(picture: &[u8], rows: usize, columns: usize) -> Vec<u8> {
    assert!(rows > 0 && columns > 0 && picture.len() == rows * columns * 4);
    // For each new place the two old ones and the share of the second, of 256.
    let places = |size: usize, n: usize| -> Vec<(usize, usize, u32)> {
        (0..size)
            .map(|i| {
                let at = (i as f64 + 0.5) * n as f64 / size as f64 - 0.5;
                let at = at.clamp(0., (n - 1) as f64);
                let a = at as usize;
                let part = ((at - a as f64) * 256.).round_ties_even() as u32;
                (a, (a + 1).min(n - 1), part)
            })
            .collect()
    };
    let mix = |a: u8, b: u8, part: u32| -> u8 {
        ((u32::from(a) * (256 - part) + u32::from(b) * part + 128) >> 8) as u8
    };
    let across = places(WIDTH, columns);
    let mut line = vec![0; columns * 4];
    let mut out = Vec::with_capacity(PICTURE);
    for (a, b, part) in places(HEIGHT, rows) {
        let row = |i: usize| &picture[i * columns * 4..(i + 1) * columns * 4];
        for ((out, &a), &b) in line.iter_mut().zip(row(a)).zip(row(b)) {
            *out = mix(a, b, part);
        }
        for &(a, b, part) in &across {
            for channel in 0..4 {
                out.push(mix(line[a * 4 + channel], line[b * 4 + channel], part));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn features_come_whole_or_not_at_all() {
        let folder = tempfile::tempdir().unwrap();
        let mut modeld = Features::open(folder.path()).unwrap();
        let mut reader = Features::open(folder.path()).unwrap();
        assert_eq!(reader.frame().unwrap(), 0);
        let mut row = vec![0_f32; 22040];
        row[CELLS.start] = 1.5;
        row[GRID.end - 1] = -2.;
        modeld.write(&row, 77).unwrap();
        let (frame, seen) = reader.newest().unwrap();
        let seen = seen.unwrap();
        assert_eq!((frame, seen.len()), (77, FEATURE_BYTES));
        assert_eq!(seen[..4], 1.5_f32.to_le_bytes());
        assert_eq!(seen[FEATURE_BYTES - 4..], (-2_f32).to_le_bytes());
        // As if modeld were in the middle of the next.
        modeld.file.write_all_at(&9_i64.to_le_bytes(), 0).unwrap();
        assert_eq!(reader.newest().unwrap(), (77, None));
        assert!(modeld.write(&row[..100], 78).is_err());
        assert_eq!(std::fs::read_dir(folder.path()).unwrap().count(), 1);
    }

    #[test]
    fn the_screen_sees_the_last_whole_picture() {
        let folder = tempfile::tempdir().unwrap();
        let painter = Pictures::open(folder.path()).unwrap();
        let screen = Pictures::open(folder.path()).unwrap();
        assert_eq!(painter.wished().unwrap(), None);
        assert_eq!(screen.newest().unwrap(), None);
        let wish = Wish {
            angle: 0.5,
            height: 6.,
            lamps: [1., 0., 1.],
        };
        screen.ask(&wish).unwrap();
        assert_eq!(painter.wished().unwrap(), Some(wish));
        for k in 1..=3_u8 {
            painter
                .write(&vec![k; PICTURE], &wish, i64::from(k) * 10)
                .unwrap();
            let newest = screen.newest().unwrap().unwrap();
            assert_eq!((newest.number, newest.frame), (k.into(), i64::from(k) * 10));
            assert_eq!((newest.angle, newest.height), (0.5, 6.));
            assert!((0. ..1.).contains(&newest.age));
            let mut pixels = Vec::new();
            screen.read(&newest, &mut pixels).unwrap();
            assert!(pixels.iter().all(|&p| p == k));
        }
        painter.clear().unwrap();
        assert_eq!(screen.newest().unwrap(), None);
        assert_eq!(painter.wished().unwrap(), Some(wish));
        assert!(painter.write(&[0; 4], &wish, 0).is_err());
    }

    /// The sums are those of the source's `enlarged` for the same picture.
    #[test]
    fn enlarged_like_the_source() {
        let small: Vec<u8> = (0..172 * 384 * 4_u32)
            .map(|i| (i.wrapping_mul(2654435761) >> 24) as u8)
            .collect();
        let large = enlarged(&small, 172, 384);
        let sum: u64 = large.iter().map(|&p| u64::from(p)).sum();
        let places = large.iter().zip((0..65521_u64).cycle());
        let weighted: u64 = places.map(|(&p, i)| u64::from(p) * i).sum();
        assert_eq!((sum, weighted), (65612815, 2115402522028));
    }

    #[test]
    fn a_flat_picture_stays_flat_when_enlarged() {
        let small: Vec<u8> = (0..172 * 384).flat_map(|_| [10, 200, 255, 0]).collect();
        let large = enlarged(&small, 172, 384);
        assert_eq!(large.len(), PICTURE);
        assert!(large
            .as_chunks::<4>()
            .0
            .iter()
            .all(|p| *p == [10, 200, 255, 0]));
    }
}
