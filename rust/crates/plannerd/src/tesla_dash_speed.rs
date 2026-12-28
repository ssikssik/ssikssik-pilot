//! Tesla DI_uiSpeed overread, compatible with opendbc/car/tesla/dash_speed.py.
//! The correction can only reduce an unmodified cruise target. There is no
//! change to the driver's set speed, the dashboard, or the CAN safety policy.
use crate::car_state::CarState;
use std::{
    fs,
    io::{self, Read, Write},
    path::{Path, PathBuf},
    sync::mpsc::{self, SyncSender},
};

pub const DASH_SPEED: u32 = 1024;
const MPH: f64 = 0.44704;
const MAX_SAMPLE: f64 = 3. * MPH;
const MIN_SAMPLES: u16 = 600;
const STARTS: [f64; 10] = [4., 8., 12., 16., 20., 24., 28., 32., 36., 40.];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Model {
    Three,
    Y,
}

impl Model {
    fn path(self) -> Option<PathBuf> {
        let filename = match self {
            Self::Three => "TESLA_MODEL_3_dash_speed.json",
            Self::Y => "TESLA_MODEL_Y_dash_speed.json",
        };
        if let Some(path) = std::env::var_os("CARROT_DASH_SPEED_PATH").filter(|s| !s.is_empty()) {
            return Some(PathBuf::from(path).with_file_name(filename));
        }
        let root = if Path::new("/data").is_dir() {
            PathBuf::from("/data")
        } else {
            PathBuf::from(std::env::var_os("HOME")?).join(".comma")
        };
        Some(root.join("carrot").join(filename))
    }
}

#[derive(Clone, Copy, Default)]
struct Bands {
    means: [f64; 10],
    counts: [u16; 10],
}

impl Bands {
    fn load(path: &Path) -> Option<Self> {
        let file = fs::File::open(path).ok()?;
        let data: serde_json::Value = serde_json::from_reader(file.take(16 * 1024)).ok()?;
        let means = data["means_mps"].as_array()?;
        let counts = data["counts"].as_array()?;
        let starts: [f64; 10] = serde_json::from_value(data["band_starts_mps"].clone()).ok()?;
        if data["version"] != 1 || starts != STARTS || means.len() != 10 || counts.len() != 10 {
            return None;
        }
        let mut bands = Self::default();
        for i in 0..10 {
            if let (Some(mean), Some(count)) = (means[i].as_f64(), counts[i].as_u64()) {
                if mean.abs() <= MAX_SAMPLE {
                    bands.means[i] = mean;
                    bands.counts[i] = count.min(6000) as u16;
                }
            }
        }
        Some(bands)
    }

    fn save(&self, path: &Path) -> io::Result<()> {
        let data = serde_json::json!({
            "version": 1,
            "band_starts_mps": STARTS,
            "means_mps": self.means.map(|m| (m * 1e5).round_ties_even() / 1e5),
            "counts": self.counts,
        });
        fs::create_dir_all(path.parent().unwrap_or(Path::new(".")))?;
        // A stale temporary file from a previous boot can share this PID.
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let tmp = path.with_extension(format!("{}.{stamp}.tmp", std::process::id()));
        let mut file = fs::File::create_new(&tmp)?;
        let result = file
            .write_all(data.to_string().as_bytes())
            .and_then(|_| fs::rename(&tmp, path));
        if result.is_err() {
            let _ = fs::remove_file(&tmp);
        }
        result
    }

    fn observe(&mut self, car: &CarState) -> bool {
        let speed = car.v_ego;
        let over = car.v_ego_cluster - speed;
        if car.standstill
            || !(4. ..44.).contains(&speed)
            || car.v_ego_cluster <= 0.
            || !car.a_ego.is_finite()
            || car.a_ego.abs() > 0.15
            || !over.is_finite()
            || over == 0.
            || over.abs() > MAX_SAMPLE
        {
            return false;
        }
        let i = ((speed - 4.) / 4.) as usize;
        self.counts[i] = (self.counts[i] + 1).min(6000);
        self.means[i] += (over - self.means[i]) / f64::from(self.counts[i]);
        true
    }

    fn overread(&self, speed: f64) -> f64 {
        let limit = MAX_SAMPLE.min(speed * 0.03 + MPH);
        let mut last = (0., 0.);
        for (i, start) in STARTS.iter().enumerate() {
            if self.counts[i] < MIN_SAMPLES {
                continue;
            }
            let center = start + 2.;
            let mean = self.means[i];
            if speed <= center {
                let fraction = (speed - last.0) / (center - last.0);
                return (last.1 + fraction * (mean - last.1)).clamp(0., limit);
            }
            last = (center, mean);
        }
        if last.0 > 0. {
            (last.1 * speed / last.0).clamp(0., limit)
        } else {
            0.
        }
    }

    fn target(&self, car: &CarState, unmodified: bool, selected: f64) -> f64 {
        if !unmodified
            || car.v_cruise == 255.
            || !matches!(car.v_clu_ratio, 0. | 1.)
            || !selected.is_finite()
            || selected < 15. * MPH
            || !self.counts.iter().any(|&n| n >= MIN_SAMPLES)
        {
            return selected;
        }
        let mut target = selected;
        for _ in 0..4 {
            target = selected - self.overread(target);
        }
        target.clamp(0., selected)
    }
}

pub(crate) struct DashSpeed {
    bands: Bands,
    save: Option<SyncSender<Bands>>,
    dirty: bool,
    last_save: f64,
}

impl DashSpeed {
    pub fn new(model: Model) -> Self {
        let path = model.path();
        let bands = path.as_deref().and_then(Bands::load).unwrap_or_default();
        // Keep JSON and disk writes off the planner loop. Failure to start
        // the writer still permits in-memory learning for this drive.
        let save = path.and_then(|path| {
            let (tx, rx) = mpsc::sync_channel::<Bands>(1);
            std::thread::Builder::new()
                .name("tesla-dash-save".into())
                .spawn(move || {
                    // plannerd may run with SCHED_FIFO. Never inherit it for file I/O.
                    #[cfg(feature = "native-skip-miri")]
                    if openpilot_platform::scheduler::other(0).is_err() {
                        return;
                    }
                    while let Ok(snapshot) = rx.recv() {
                        let _ = snapshot.save(&path);
                    }
                })
                .ok()
                .map(|_| tx)
        });
        Self {
            bands,
            save,
            dirty: false,
            last_save: 0.,
        }
    }

    pub fn update(
        &mut self,
        car: &CarState,
        fresh: bool,
        now: f64,
        unmodified: bool,
        selected: f64,
    ) -> f64 {
        if fresh && car.can_valid {
            self.dirty |= self.bands.observe(car);
            if self.dirty && now - self.last_save >= 120. {
                self.last_save = now;
                if let Some(tx) = &self.save {
                    self.dirty = tx.try_send(self.bands).is_err();
                }
            }
        }
        self.bands.target(car, unmodified, selected)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(speed: f64, over: f64) -> CarState {
        CarState {
            v_ego: speed,
            v_ego_cluster: speed + over,
            v_cruise: speed * 3.6,
            can_valid: true,
            ..CarState::default()
        }
    }

    #[test]
    fn learns_only_from_fresh_steady_samples_and_saves_at_most_every_two_minutes() {
        let (tx, rx) = mpsc::sync_channel(1);
        let mut dash = DashSpeed {
            bands: Bands::default(),
            save: Some(tx),
            dirty: false,
            last_save: 0.,
        };
        let car = sample(26., 0.31);
        for invalid in [
            CarState {
                standstill: true,
                ..car.clone()
            },
            CarState {
                can_valid: false,
                ..car.clone()
            },
            CarState {
                a_ego: 0.151,
                ..car.clone()
            },
            CarState {
                a_ego: f64::NAN,
                ..car.clone()
            },
            sample(26., f64::NAN),
            sample(26., 1.35),
            sample(26., 0.),
            sample(3.99, 0.2),
            sample(44., 0.2),
        ] {
            assert_eq!(dash.update(&invalid, true, 0., true, 26.), 26.);
        }
        dash.update(&car, false, 1., true, 26.);
        assert_eq!(dash.bands.counts, [0; 10]);
        for _ in 0..599 {
            assert_eq!(dash.update(&car, true, 119., true, 26.), 26.);
        }
        assert!(rx.try_recv().is_err());
        let target = dash.update(&car, true, 120., true, 26.);
        assert!((25.68..25.71).contains(&target));
        assert_eq!(rx.try_recv().unwrap().counts[5], 600);
        dash.update(&car, true, 239.99, true, 26.);
        assert!(rx.try_recv().is_err());
        dash.update(&car, true, 240., true, 26.);
        assert_eq!(rx.try_recv().unwrap().counts[5], 602);
    }

    #[test]
    fn python_interpolation_and_limits_match_without_double_correction() {
        let mut bands = Bands::default();
        for _ in 0..600 {
            for (speed, over) in [(10., 0.1), (26., 0.31), (34., 0.48)] {
                assert!(bands.observe(&sample(speed, over)));
            }
        }
        // Python DashSpeed.planner_target for these same three learned bands.
        for (v, expected) in [
            (6., 6.),
            (7., 6.93069307),
            (10., 9.9009901),
            (19., 18.78470080836319),
            (26., 25.694016048562013),
            (34., 33.529987855937506),
            (40., 39.4431554745561),
        ] {
            let mut car = sample(v, 0.1);
            assert!((bands.target(&car, true, v) - expected).abs() < 1e-9);
            car.v_clu_ratio = 1.;
            assert!((bands.target(&car, true, v) - expected).abs() < 1e-9);
            assert_eq!(bands.target(&car, false, v), v);
            car.v_clu_ratio = 0.99;
            assert_eq!(bands.target(&car, true, v), v);
            car.v_clu_ratio = 0.;
            car.v_cruise = 255.;
            assert_eq!(bands.target(&car, true, v), v);
        }
        bands.means.fill(-0.1);
        assert_eq!(bands.target(&sample(26., -0.1), true, 26.), 26.);
        bands.means.fill(MAX_SAMPLE);
        assert!(bands.overread(7.) <= 7. * 0.03 + MPH);
        assert_eq!(bands.overread(40.), MAX_SAMPLE);
    }

    #[test]
    fn persisted_python_schema_limits_untrusted_samples() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir
            .path()
            .join("data")
            .join("TESLA_MODEL_Y_dash_speed.json");
        let mut bands = Bands::default();
        for _ in 0..600 {
            bands.observe(&sample(26., 0.31));
        }
        bands.save(&path).unwrap();
        let restored = Bands::load(&path).unwrap();
        assert_eq!(restored.counts, bands.counts);
        assert_eq!(restored.means[5], 0.31);
        let mut data: serde_json::Value =
            serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        data["means_mps"][5] = serde_json::json!(10);
        data["counts"][6] = serde_json::json!(999999);
        fs::write(&path, data.to_string()).unwrap();
        assert_eq!(Bands::load(&path).unwrap().counts[5], 0);
        assert_eq!(Bands::load(&path).unwrap().counts[6], 6000);
        data["band_starts_mps"][0] = serde_json::json!(0);
        fs::write(&path, data.to_string()).unwrap();
        assert!(Bands::load(&path).is_none());
        fs::write(&path, b"{").unwrap();
        assert!(Bands::load(&path).is_none());
    }
}
