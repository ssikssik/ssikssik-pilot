//! Optional source-compatible 48-byte worker progress record.
//! The worker replaces the whole record; the supervisor reads before termination.
use serde_json::{json, Value};
use std::{
    cell::RefCell,
    fs::{File, OpenOptions},
    io::{Read, Seek, SeekFrom},
    os::unix::fs::FileExt,
    path::Path,
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc,
    },
};

mod watchdog;
pub(crate) use watchdog::Watchdog;

pub const STAGES: [&str; 20] = [
    "starting",
    "verify_model",
    "load_model",
    "prepare_runtime",
    "bind_buffers",
    "idle",
    "input_upload",
    "warp",
    "model_call",
    "output_read",
    "publish",
    "local_prepare",
    "open_gpu",
    "upload_weights",
    "bind_model",
    "create_queues",
    "reset_state",
    "reset_sync",
    "reset_drain",
    "reset_shared",
];
const SIZE: usize = 48;

fn seconds(clock: rustix::time::ClockId) -> f64 {
    let value = rustix::time::clock_gettime(clock);
    value.tv_sec as f64 + value.tv_nsec as f64 * 1e-9
}

/// One record: generation, stage, frame, stage start, thread CPU and thread ID.
type Words = [AtomicU64; SIZE / 8];

/// The worker thread publishes each stage twice: to `words` for the watchdog in
/// this process, and to the file for the supervisor. One positioned write of an
/// even generation replaces the whole file record.
struct Record {
    file: File,
    words: Arc<Words>,
    generation: u64,
    frame: u64,
}
impl Record {
    fn open(path: &Path) -> std::io::Result<Self> {
        let file = OpenOptions::new()
            .create(true)
            .truncate(true)
            .write(true)
            .open(path)?;
        file.set_len(SIZE as u64)?;
        Ok(Self {
            file,
            words: Arc::default(),
            generation: 0,
            frame: 0,
        })
    }
    fn mark(&mut self, stage: usize) {
        self.generation = self.generation.wrapping_add(2).max(2);
        let record = [
            self.generation,
            stage as u64,
            self.frame,
            seconds(rustix::time::ClockId::Monotonic).to_bits(),
            seconds(rustix::time::ClockId::ThreadCPUTime).to_bits(),
            rustix::thread::gettid().as_raw_nonzero().get() as u64,
        ];
        self.words[0].store(self.generation - 1, Ordering::SeqCst);
        for (slot, value) in self.words.iter().zip(record).skip(1) {
            slot.store(value, Ordering::SeqCst);
        }
        self.words[0].store(self.generation, Ordering::SeqCst);
        let mut bytes = [0; SIZE];
        for (target, value) in bytes.chunks_exact_mut(8).zip(record) {
            target.copy_from_slice(&value.to_le_bytes());
        }
        // Diagnostics are optional: a full or failing disk never stops inference.
        let _ = self.file.write_all_at(&bytes, 0);
    }
}
thread_local! { static PROGRESS: RefCell<Option<Record>> = const { RefCell::new(None) }; }

/// The record this thread is publishing, for a watchdog on another thread.
pub(crate) fn current() -> Option<Arc<Words>> {
    PROGRESS.with(|value| {
        value
            .borrow()
            .as_ref()
            .map(|record| Arc::clone(&record.words))
    })
}

/// Diagnostics are optional: failure to open must never prevent inference.
pub fn initialize(path: &Path) {
    PROGRESS.with(|value| *value.borrow_mut() = Record::open(path).ok());
    mark("starting");
}
pub fn mark(stage: &str) {
    let Some(stage) = STAGES.iter().position(|value| *value == stage) else {
        return;
    };
    PROGRESS.with(|value| {
        if let Some(value) = value.borrow_mut().as_mut() {
            value.mark(stage);
        }
    });
}
pub fn next_frame() {
    PROGRESS.with(|value| {
        if let Some(value) = value.borrow_mut().as_mut() {
            value.frame = value.frame.saturating_add(1);
        }
    });
}

pub fn load_stage(stage: &str) {
    mark(stage);
    eprintln!("eGPU worker startup: {stage}");
}

fn read_record(path: &Path) -> std::io::Result<[u8; SIZE]> {
    let mut file = File::open(path)?;
    let mut first = [0; SIZE];
    let mut second = [0; SIZE];
    file.read_exact(&mut first)?;
    file.seek(SeekFrom::Start(0))?;
    file.read_exact(&mut second)?;
    if first != second {
        return Err(std::io::ErrorKind::WouldBlock.into());
    }
    Ok(first)
}

/// Only a stable first-frame transform record can shorten the 20s deadline.
pub(crate) fn first_warp_stalled(path: &Path) -> bool {
    let Ok(record) = read_record(path) else {
        return false;
    };
    let word = |n: usize| u64::from_le_bytes(record[n * 8..n * 8 + 8].try_into().unwrap());
    let age = seconds(rustix::time::ClockId::Monotonic) - f64::from_bits(word(3));
    word(0) != 0
        && word(0).is_multiple_of(2)
        && word(2) == 1
        && matches!(
            STAGES.get(word(1) as usize),
            Some(&"warp" | &"local_prepare")
        )
        && (5.0..86400.0).contains(&age)
}

/// Bounded, nonblocking best-effort reads, also usable with a fixture proc root.
pub fn snapshot(path: &Path, pid: u32, proc_root: &Path) -> Value {
    let mut result = json!({"pid":pid});
    if let Ok(record) = read_record(path) {
        let fields: Vec<u64> = record
            .chunks_exact(8)
            .map(|bytes| u64::from_le_bytes(bytes.try_into().unwrap()))
            .collect();
        let age = seconds(rustix::time::ClockId::Monotonic) - f64::from_bits(fields[3]);
        let stage = usize::try_from(fields[1])
            .ok()
            .and_then(|index| STAGES.get(index));
        if fields[0] != 0 && fields[0].is_multiple_of(2) && (0.0..86400.0).contains(&age) {
            if let Some(stage) = stage {
                result["stage"] = json!(stage);
                result["frame"] = json!(fields[2]);
                result["stage_age_ms"] = json!((age * 1e6).round_ties_even() / 1000.0);
                result["thread_cpu_seconds"] = json!(f64::from_bits(fields[4]));
                result["thread_id"] = json!(fields[5]);
            }
        }
    }
    let tid = result["thread_id"].as_u64().unwrap_or(u64::from(pid));
    let task = proc_root
        .join(pid.to_string())
        .join("task")
        .join(tid.to_string());
    for name in ["stat", "schedstat", "wchan"] {
        if let Ok(file) = File::open(task.join(name)) {
            let mut bytes = Vec::new();
            if file.take(2048).read_to_end(&mut bytes).is_ok() {
                result[name] = json!(String::from_utf8_lossy(&bytes).trim());
            }
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn short_deadline_requires_stable_first_transform() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("progress");
        assert!(!first_warp_stalled(&path));
        let check = |stage: &str, frame: u64, generation: u64, age: f64| {
            let words = [
                generation,
                STAGES.iter().position(|s| *s == stage).unwrap() as u64,
                frame,
                (seconds(rustix::time::ClockId::Monotonic) - age).to_bits(),
                0,
                0,
            ];
            std::fs::write(
                &path,
                words
                    .into_iter()
                    .flat_map(u64::to_le_bytes)
                    .collect::<Vec<_>>(),
            )
            .unwrap();
            first_warp_stalled(&path)
        };
        for stage in ["warp", "local_prepare"] {
            assert!(check(stage, 1, 2, 5.1));
            assert!(!check(stage, 1, 2, 3.));
            assert!(!check(stage, 2, 2, 6.));
            assert!(!check(stage, 1, 3, 6.));
        }
        assert!(!check("model_call", 1, 2, 7.));
        assert!(!check("input_upload", 1, 2, 7.));
    }
    #[test]
    fn actual_shared_record_tracks_all_source_stages_and_frames() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("progress");
        initialize(&path);
        for (index, stage) in STAGES.iter().enumerate() {
            mark(stage);
            let value = snapshot(&path, std::process::id(), Path::new("/proc"));
            assert_eq!(value["stage"], *stage);
            assert_eq!(value["frame"], index as u64);
            assert!(value["stage_age_ms"].as_f64().unwrap() >= 0.0);
            assert!(value["thread_cpu_seconds"].as_f64().unwrap() >= 0.0);
            assert!(value["thread_id"].as_u64().unwrap() > 0);
            next_frame();
        }
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(bytes.len(), 48);
        assert_eq!(u64::from_le_bytes(bytes[..8].try_into().unwrap()) % 2, 0);
        // Missing/invalid diagnostic storage never stops worker execution.
        initialize(&root.path().join("absent/progress"));
        mark("model_call");
    }
    #[test]
    fn malformed_records_never_supply_a_stage_and_proc_reads_are_bounded() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("progress");
        let task = root.path().join("42/task/42");
        std::fs::create_dir_all(&task).unwrap();
        std::fs::write(task.join("stat"), "x".repeat(4096)).unwrap();
        for bytes in [vec![], vec![0; 47], vec![0; 48], vec![255; 48]] {
            std::fs::write(&path, bytes).unwrap();
            let value = snapshot(&path, 42, root.path());
            assert!(value.get("stage").is_none());
            assert_eq!(value["stat"].as_str().unwrap().len(), 2048);
        }
    }
}
