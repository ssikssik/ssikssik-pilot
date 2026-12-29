use crate::{
    config::Config, controller::Controls, interface::ControlInterface, parameters, platform, Error,
    SERVICES,
};
use openpilot_control_policy::numerics::Numerics;
use openpilot_logging::{
    log_site,
    producer::Factory,
    record::{Level, Record},
};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::{Options, Poll},
};
use openpilot_params::Params;
use std::{
    collections::{HashMap, VecDeque},
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

/// Non-safety settings read every 100 Hz tick are reused for 100 ms, matching
/// Python `controlsd.py` (`SETTINGS_CACHE_TTL = 0.1`). Safety toggles always
/// bypass this cache so disengagement/reboot requests apply immediately.
const SETTINGS_CACHE_TTL: Duration = Duration::from_millis(100);

fn bypass_settings_cache(key: &str) -> bool {
    matches!(key, "AlwaysLateral" | "ImpactDashcamReboot")
}

#[derive(Clone)]
enum CachedValue {
    Integer(i32),
    Float(f64),
    Boolean(bool),
    String(Option<String>),
}

struct CachedParams<'a, P> {
    inner: &'a mut P,
    ttl: Duration,
    entries: HashMap<&'static str, (Instant, CachedValue)>,
}

impl<'a, P> CachedParams<'a, P> {
    fn new(inner: &'a mut P, ttl: Duration) -> Self {
        Self {
            inner,
            ttl,
            entries: HashMap::new(),
        }
    }
}

impl<P: crate::parameters::Parameters> crate::parameters::Parameters for CachedParams<'_, P> {
    fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
        if bypass_settings_cache(key) {
            return self.inner.integer(key);
        }
        let now = Instant::now();
        if let Some((at, CachedValue::Integer(value))) = self.entries.get(key) {
            if now.duration_since(*at) < self.ttl {
                return Ok(*value);
            }
        }
        let value = self.inner.integer(key)?;
        self.entries.insert(key, (now, CachedValue::Integer(value)));
        Ok(value)
    }
    fn float(&mut self, key: &'static str) -> Result<f64, Error> {
        if bypass_settings_cache(key) {
            return self.inner.float(key);
        }
        let now = Instant::now();
        if let Some((at, CachedValue::Float(value))) = self.entries.get(key) {
            if now.duration_since(*at) < self.ttl {
                return Ok(*value);
            }
        }
        let value = self.inner.float(key)?;
        self.entries.insert(key, (now, CachedValue::Float(value)));
        Ok(value)
    }
    fn boolean(&mut self, key: &'static str) -> Result<bool, Error> {
        if bypass_settings_cache(key) {
            return self.inner.boolean(key);
        }
        let now = Instant::now();
        if let Some((at, CachedValue::Boolean(value))) = self.entries.get(key) {
            if now.duration_since(*at) < self.ttl {
                return Ok(*value);
            }
        }
        let value = self.inner.boolean(key)?;
        self.entries.insert(key, (now, CachedValue::Boolean(value)));
        Ok(value)
    }
    fn string(&mut self, key: &'static str) -> Result<Option<String>, Error> {
        if bypass_settings_cache(key) {
            return self.inner.string(key);
        }
        let now = Instant::now();
        if let Some((at, CachedValue::String(value))) = self.entries.get(key) {
            if now.duration_since(*at) < self.ttl {
                return Ok(value.clone());
            }
        }
        let value = self.inner.string(key)?;
        self.entries
            .insert(key, (now, CachedValue::String(value.clone())));
        Ok(value)
    }
    fn put_integer(&mut self, key: &'static str, value: i32) -> Result<(), Error> {
        self.entries.remove(key);
        self.inner.put_integer(key, value)
    }
    fn put_boolean(&mut self, key: &'static str, value: bool) -> Result<(), Error> {
        self.entries.remove(key);
        self.inner.put_boolean(key, value)
    }
}

pub struct Monitor {
    last: f64,
    next: f64,
    pub remaining: f64,
    pub frames: u64,
    intervals: VecDeque<f64>,
}
impl Default for Monitor {
    fn default() -> Self {
        Self {
            last: -1.,
            next: -1.,
            remaining: 0.,
            frames: 0,
            intervals: VecDeque::from([0.01]),
        }
    }
}
impl Monitor {
    pub fn monitor(&mut self, mut clock: impl FnMut() -> f64) {
        if self.last < 0. {
            self.next = clock() + 0.01;
            self.last = clock();
        }
        let previous = self.last;
        self.last = clock();
        if self.intervals.len() == 100 {
            self.intervals.pop_front();
        }
        self.intervals.push_back(self.last - previous);
        self.remaining = self.next - clock();
        self.next += 0.01;
        self.frames += 1;
    }
}
pub fn run(frames: Option<u64>, assets: &Path, numerics: &Path) -> Result<(), Error> {
    platform::configure()?;
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;
    let mut params = Params::for_runtime()?;
    let mut logger = Factory::for_runtime()?.logger();
    logger.emit(
        log_site!(),
        Record::text(Level::Info, "controlsd is waiting for CarParams".into()),
    )?;
    let config = loop {
        if stop.load(Ordering::Relaxed) {
            return Ok(());
        }
        let bytes = parameters::raw(&params, "CarParams")?;
        if !bytes.is_empty() {
            break Config::decode(&bytes)?;
        }
        thread::sleep(Duration::from_millis(100));
    };
    logger.emit(
        log_site!(),
        Record::text(Level::Info, "controlsd got CarParams".into()),
    )?;
    let interface = ControlInterface::new(&config, &mut params, assets, Numerics::load(numerics)?)?;
    let mut subscriber = SubMaster::for_runtime(
        &SERVICES,
        Options {
            poll: Poll::One("selfdriveState".into()),
            ..Options::default()
        },
    )?;
    let mut publisher = PubMaster::for_runtime(&["carControl", "controlsState"])?;
    let guard_turn = openpilot_drive_profiles::drive_profile(&config.fingerprint).turn_brake_guard;
    let mut transition_clock =
        openpilot_control_policy::transition_clock::TransitionClock::default();
    let mut controls = Controls::new(config, interface, &mut params)?;
    let mut monitor = Monitor::default();
    let mut model = crate::inputs::Model::default();
    let mut cached_params = CachedParams::new(&mut params, SETTINGS_CACHE_TTL);
    while !stop.load(Ordering::Relaxed) {
        subscriber.update(Duration::from_millis(15))?;
        if subscriber.state.topic("modelV2")?.updated {
            use crate::parameters::Parameters;
            model = crate::input_decode::decode_model(
                &subscriber.state,
                !controls.config.meb()
                    || cached_params.integer("LanelessCentering")? > 0
                    || cached_params.integer("JetlinkLaneChangeBoost")? > 100
                    || cached_params.integer("PocketLaneHold")? > 0,
            )?;
        }
        let (now, fresh) = if guard_turn {
            let (mono, boot) = openpilot_control_policy::transition_clock::read_pair(
                || (platform::monotonic() * 1e9).round() as u64,
                platform::boottime_ns,
            );
            (mono as f64 * 1e-9, transition_clock.sample(mono, boot) != 0)
        } else {
            (platform::monotonic(), true)
        };
        let mut input = crate::input_decode::decode_with_model(&subscriber.state, now, model)?;
        input.transition.current &= fresh;
        input.transition.motion_valid &= fresh;
        let command = controls.control(&input, &mut cached_params)?;
        for error in &command.errors {
            logger.emit(log_site!(), Record::text(Level::Error, error.clone()))?;
        }
        let packets =
            crate::publication::publish(&mut controls, &input, &command, &mut cached_params, || {
                (platform::monotonic() * 1e9) as u64
            })?;
        publisher.send("controlsState", &packets[0])?;
        publisher.send("carControl", &packets[1])?;
        model = input.model;
        monitor.monitor(platform::monotonic);
        if frames.is_some_and(|limit| monitor.frames >= limit) {
            break;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parameters::Parameters;

    #[derive(Default)]
    struct CountingParams {
        int_val: i32,
        bool_val: bool,
        reads: usize,
    }

    impl Parameters for CountingParams {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            self.reads += 1;
            Ok(self.int_val)
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            self.reads += 1;
            Ok(0.0)
        }
        fn boolean(&mut self, _: &'static str) -> Result<bool, Error> {
            self.reads += 1;
            Ok(self.bool_val)
        }
        fn string(&mut self, _: &'static str) -> Result<Option<String>, Error> {
            self.reads += 1;
            Ok(None)
        }
        fn put_integer(&mut self, _: &'static str, value: i32) -> Result<(), Error> {
            self.int_val = value;
            Ok(())
        }
        fn put_boolean(&mut self, _: &'static str, value: bool) -> Result<(), Error> {
            self.bool_val = value;
            Ok(())
        }
    }

    #[test]
    fn cached_params_reuses_non_safety_keys_and_bypasses_safety_toggles() {
        let mut raw = CountingParams {
            int_val: 5,
            bool_val: false,
            reads: 0,
        };
        let mut cached = CachedParams::new(&mut raw, Duration::from_secs(60));
        assert_eq!(cached.integer("LanelessCentering").unwrap(), 5);
        assert_eq!(cached.integer("LanelessCentering").unwrap(), 5);
        assert_eq!(cached.inner.reads, 1);

        // Safety toggles must bypass cache immediately on every read.
        assert!(!cached.boolean("AlwaysLateral").unwrap());
        cached.inner.bool_val = true;
        assert!(cached.boolean("AlwaysLateral").unwrap());
        assert!(cached.boolean("ImpactDashcamReboot").unwrap());
        assert_eq!(cached.inner.reads, 4);

        // Writes invalidate cached entries.
        cached.put_integer("LanelessCentering", 9).unwrap();
        assert_eq!(cached.integer("LanelessCentering").unwrap(), 9);
        assert_eq!(cached.inner.reads, 5);
    }
}
