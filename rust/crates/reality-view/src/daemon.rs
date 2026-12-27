use openpilot_cereal::log_capnp::{event, live_calibration_data::Status};
use openpilot_logging::{
    log_site,
    producer::{Factory, Logger},
    record::{Level, Record},
    Fields, Value,
};
use openpilot_model_runtime::qcom::recorded::{Buffer, QcomProgram, Recording};
use openpilot_msgq::Subscriber;
use openpilot_reality_view::{
    memory::{self, enlarged, Features, Pictures, BEHIND, GRID_AT},
    monotonic,
    pose::swung,
    schedule::{Motion, Next, Order, Report, Turns, FRAME},
    view::{Chip, View},
};
use std::{
    io,
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

/// Written by tools/reality_view/export_commands.py. The process starts in the
/// installation's root.
const PROGRAMS: &str = "openpilot/selfdrive/modeld/parallax/reality/view.bin";
const CORES: std::ops::Range<usize> = 0..4;
/// Priority of our work on the graphics chip, 0 to 15: the screen and the driving
/// nets have 8.
const LAST_IN_LINE: u8 = 15;
/// s without new features: modeld drives with another net and has the chip for
/// itself.
const FEATURES_LATE: f64 = 5.;
/// kB that must stay free for all others.
const MEMORY_LEFT: u64 = 200_000;

type Error = Box<dyn std::error::Error>;

/// Not an error: the manager wants us to end.
#[derive(Debug)]
struct Stopped;
impl std::fmt::Display for Stopped {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("stopped")
    }
}
impl std::error::Error for Stopped {}

/// s of the clock of the camera's frames: it goes on while the system sleeps.
fn boottime() -> f64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
    now.tv_sec as f64 + now.tv_nsec as f64 / 1e9
}

fn subscribe(name: &str, conflate: bool) -> Result<Subscriber, Error> {
    let service = openpilot_messaging::services::lookup(name).ok_or("unknown service")?;
    Ok(Subscriber::for_runtime(name, conflate, service.queue_size)?)
}
fn parsed<T>(
    bytes: &[u8],
    read: impl FnOnce(event::Reader<'_>) -> Result<T, capnp::Error>,
) -> Result<T, capnp::Error> {
    let message = capnp::serialize::read_message(bytes, capnp::message::ReaderOptions::new())?;
    read(message.get_root::<event::Reader>()?)
}

/// The graphics chip, each part of the programs only when it is its turn.
struct Turned {
    program: QcomProgram,
    stop: Arc<AtomicBool>,
    odometry: Subscriber,
    turns: Turns,
    motion: Motion,
    /// ms since the start.
    all_work: f64,
}
impl Turned {
    /// modeld's answers: when its frames begin, and how the car moved in them.
    fn listen(&mut self) -> Result<(), Error> {
        while let Some(bytes) = self.odometry.receive(Duration::ZERO)? {
            let asleep = boottime() - monotonic();
            parsed(&bytes, |event| {
                let event::CameraOdometry(odometry) = event.which()? else {
                    return Ok(());
                };
                let odometry = odometry?;
                self.turns.answer(
                    event.get_log_mono_time() as f64 / 1e9 + asleep,
                    odometry.get_timestamp_eof() as f64 / 1e9,
                );
                let (trans, rot) = (odometry.get_trans()?, odometry.get_rot()?);
                if trans.len() == 3 && rot.len() == 3 {
                    let three = |list: capnp::primitive_list::Reader<'_, f32>| {
                        std::array::from_fn(|i| f64::from(list.get(i as u32)))
                    };
                    self.motion
                        .push(odometry.get_frame_id().into(), three(trans), three(rot));
                }
                Ok(())
            })?;
        }
        Ok(())
    }
    fn alive(&self) -> Result<(), Error> {
        if self.stop.load(Ordering::Relaxed) {
            return Err(Stopped.into());
        }
        Ok(())
    }
}
impl Chip for Turned {
    type Buffer = Buffer;
    type Error = Error;
    fn parts(&self, stage: &str) -> Result<usize, Error> {
        Ok(self.program.parts(stage)?.len())
    }
    fn outputs(&self, stage: &str) -> Result<Vec<Buffer>, Error> {
        Ok(self.program.outputs(stage)?)
    }
    fn allocate(&mut self, bytes: usize) -> Result<Buffer, Error> {
        Ok(self.program.allocate(bytes)?)
    }
    fn write(&mut self, buffer: Buffer, bytes: &[u8]) -> Result<(), Error> {
        Ok(self.program.write(buffer, bytes)?)
    }
    fn read(&self, buffer: Buffer, bytes: usize) -> Result<&[u8], Error> {
        Ok(self.program.read(buffer, bytes)?)
    }
    fn clear(&mut self, buffer: Buffer, bytes: usize) -> Result<(), Error> {
        Ok(self.program.clear(buffer, bytes)?)
    }
    fn copy(&mut self, from: Buffer, to: Buffer, bytes: usize) -> Result<(), Error> {
        Ok(self.program.copy(from, to, bytes)?)
    }
    fn run(&mut self, stage: &str, part: usize, inputs: &[Buffer]) -> Result<(), Error> {
        let need = self.program.parts(stage)?[part];
        loop {
            self.alive()?;
            self.listen()?;
            let wait = self.turns.left(need, boottime());
            if wait <= 0. {
                break;
            }
            // Not in one go: an answer may come.
            std::thread::sleep(Duration::from_secs_f64(wait.min(0.02)));
        }
        self.program.run(stage, part, inputs)?;
        self.all_work += need;
        Ok(())
    }
}

fn check_memory() -> Result<(), Error> {
    let text = std::fs::read_to_string("/proc/meminfo")?;
    let free: u64 = text
        .lines()
        .find_map(|line| line.strip_prefix("MemAvailable:"))
        .and_then(|rest| rest.split_whitespace().next())
        .ok_or("no MemAvailable")?
        .parse()?;
    if free < MEMORY_LEFT {
        return Err(format!("only {} MB left for all others", free / 1000).into());
    }
    Ok(())
}

/// Until modeld writes a new frame's features.
fn wait_for_features(features: &Features, stop: &AtomicBool) -> Result<(), Error> {
    let old = features.frame()?;
    while features.frame()? == old {
        if stop.load(Ordering::Relaxed) {
            return Err(Stopped.into());
        }
        std::thread::sleep(Duration::from_millis(500));
    }
    Ok(())
}

fn event(logger: &mut Logger, name: &str, fields: serde_json::Value) -> Result<(), Error> {
    let mut all = Fields::new();
    if let serde_json::Value::Object(object) = fields {
        for (key, value) in object {
            all.insert(key, Value::from_json(value)?);
        }
    }
    logger.emit(log_site!(), Record::event(name, vec![], all)?)?;
    Ok(())
}

fn calibrate(view: &mut View<Turned>, calibration: &mut Subscriber) -> Result<(), Error> {
    let Some(bytes) = calibration.receive(Duration::ZERO)? else {
        return Ok(());
    };
    let rpy = parsed(&bytes, |event| {
        let event::LiveCalibration(calibration) = event.which()? else {
            return Ok(None);
        };
        let calibration = calibration?;
        let rpy = calibration.get_rpy_calib()?;
        if calibration.get_cal_status()? != Status::Calibrated || rpy.len() != 3 {
            return Ok(None);
        }
        Ok(Some(std::array::from_fn(|i| f64::from(rpy.get(i as u32)))))
    })?;
    match rpy {
        Some(rpy) => view.calibrate(rpy),
        None => Ok(()),
    }
}

#[allow(unsafe_code)]
fn load(stop: &Arc<AtomicBool>) -> Result<View<Turned>, Error> {
    let recording = Recording::load(Path::new(PROGRAMS))?;
    // SAFETY: the file comes with the code. Its command streams are the official
    // programs, and the exporter checked where each of their addresses goes.
    let program = unsafe { QcomProgram::new(&recording, LAST_IN_LINE)? };
    View::new(
        Turned {
            program,
            stop: stop.clone(),
            odometry: subscribe("cameraOdometry", false)?,
            turns: Turns::default(),
            motion: Motion::default(),
            all_work: 0.,
        },
        recording.conf(),
    )
}

fn run(pictures: &Pictures, stop: &Arc<AtomicBool>, logger: &mut Logger) -> Result<(), Error> {
    pictures.clear()?;
    let mut features = Features::open(&memory::folder())?;
    wait_for_features(&features, stop)?;
    check_memory()?;
    let mut view = load(stop)?;
    let mut calibration = subscribe("liveCalibration", true)?;
    view.warm_up()?;
    check_memory()?;
    event(logger, "reality view ready", serde_json::Value::Null)?;
    // A frame from before we started is old.
    let mut frame = features.frame()?;
    // modeld's newest frame, when it came.
    let (mut newest, mut came) = (frame, None);
    let (mut order, mut report) = (Order::default(), Report::new(monotonic()));
    let behind = (BEHIND / (FRAME / 1e3)).round() as i64;
    loop {
        view.chip.alive()?;
        let now = monotonic();
        let wish = pictures.wished()?;
        let current = features.frame()?;
        if current != newest {
            (newest, came) = (current, Some(now));
        } else if came.is_some_and(|came| now - came > FEATURES_LATE) {
            // Another net drives. The next features may come after a long way:
            // nothing of the memory fits then.
            event(
                logger,
                "reality view waits: no more features",
                serde_json::Value::Null,
            )?;
            pictures.clear()?;
            wait_for_features(&features, stop)?;
            check_memory()?;
            view.forget()?;
            view.chip.listen()?;
            view.chip.motion = Motion::default();
            frame = features.frame()?;
            (newest, came, order) = (frame, None, Order::default());
            event(logger, "reality view goes on", serde_json::Value::Null)?;
            continue;
        }
        if let Some(sent) = report.take(now, view.chip.all_work) {
            event(logger, "reality view pictures", sent)?;
        }
        let work = view.chip.all_work;
        match order.next(now, current != frame, wish.is_some(), !view.drawable()) {
            Next::Moment => {
                let (at, seen) = features.newest()?;
                view.chip.listen()?;
                if view.chip.motion.newest() < Some(at) {
                    // jetlinkd is faster than modeld, whose odometry for this
                    // frame comes in a moment. Without it the look would be put
                    // where the car was a frame before.
                    std::thread::sleep(Duration::from_millis(2));
                    continue;
                }
                frame = at;
                if let Some(seen) = seen {
                    order.moment_begins(now);
                    calibrate(&mut view, &mut calibration)?;
                    view.chip.listen()?;
                    let way = view.chip.motion.until(frame);
                    view.go(way);
                    view.look(&seen[..GRID_AT], &seen[GRID_AT..])?;
                    check_memory()?;
                }
            }
            Next::Part => {
                let last = view.look_on()?;
                order.part_done(view.chip.all_work - work, last);
                report.moments += usize::from(last);
            }
            Next::Picture => {
                let Some(wish) = wish else { continue };
                order.picture_begins(now);
                view.chip.listen()?;
                // The street as it is around the car now.
                let way = view.chip.motion.until(current);
                view.go(way);
                let then = current - behind;
                let back = view.chip.motion.back(then);
                let (eye, look_at) = swung(wish.angle, wish.height);
                let (rows, columns) = view.size();
                let picture = view.draw(eye, look_at, wish.lamps, back)?;
                // First out of the chip's memory, which is slow to read.
                let picture = enlarged(&picture.to_vec(), rows, columns);
                pictures.write(&picture, &wish, then)?;
                report.picture(monotonic(), order.seen);
            }
            Next::Wait => std::thread::sleep(Duration::from_millis(5)),
        }
    }
}

/// Only what is left over from the others.
fn stand_back() -> io::Result<()> {
    openpilot_platform::scheduler::other(0)?;
    let mut cores = rustix::thread::CpuSet::new();
    CORES.for_each(|core| cores.set(core));
    rustix::thread::sched_setaffinity(None, &cores)?;
    rustix::process::setpriority_process(None, 15)?;
    // When the memory is full, this is what goes.
    std::fs::write("/proc/self/oom_score_adj", "1000")
}

pub fn main() -> io::Result<()> {
    let other = |error: Error| io::Error::other(error.to_string());
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, stop.clone())?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, stop.clone())?;
    let mut logger = Factory::for_runtime()
        .map_err(|error| other(error.into()))?
        .logger();
    let failed = |logger: &mut Logger, text: &str, error: &dyn std::fmt::Display| {
        let record = Record::text(Level::Error, text.into()).with_exception(error.to_string());
        if let Err(error) = logger.emit(log_site!(), record) {
            eprintln!("{text}: {error}");
        }
    };
    if let Err(error) = stand_back() {
        failed(&mut logger, "reality view keeps its scheduling", &error);
    }
    let pictures = Pictures::open(&memory::folder())?;
    if let Err(error) = run(&pictures, &stop, &mut logger) {
        if !error.is::<Stopped>() {
            failed(&mut logger, "reality view failed", &error);
        }
    }
    pictures.clear()
}
