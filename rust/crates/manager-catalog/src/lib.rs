//! Ordered manager catalog policy ported from system/manager/process_config.py.
//! Source launch metadata is provenance, not executable fallback configuration.
pub mod binding;
mod catalog;
pub use catalog::{catalog, Descriptor, ImportConfig, RustAvailability, SourceProcess};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("fatal Cython get_int conversion for {key}: {source}")]
    Integer {
        key: String,
        source: openpilot_beepd::IntegerError,
    },
    #[error("parameter exception: {0}")]
    Parameter(#[from] openpilot_params::Error),
}

/// Integer conversion errors are fatal at the original Cython boundary, even
/// within a Python `except Exception` block. Callers must not default them.
pub trait Parameters {
    fn get_bool(&mut self, key: &str) -> Result<bool, Error>;
    fn get_int(&mut self, key: &str) -> Result<i32, Error>;
    fn get_bool_default(&mut self, key: &str) -> Result<bool, Error>;
    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Error>;
}

fn raw(params: &openpilot_params::Params, key: &str) -> Result<Vec<u8>, Error> {
    match params.get(key) {
        Ok(value) => Ok(value.unwrap_or_default()),
        // The source C++ read_file returns empty on filesystem read errors.
        Err(openpilot_params::Error::Io(_)) => Ok(Vec::new()),
        Err(error) => Err(error.into()),
    }
}

impl Parameters for openpilot_params::Params {
    fn get_bool(&mut self, key: &str) -> Result<bool, Error> {
        Ok(raw(self, key)? == b"1")
    }
    fn get_int(&mut self, key: &str) -> Result<i32, Error> {
        integer_value(key, &raw(self, key)?)
    }
    fn get_bool_default(&mut self, key: &str) -> Result<bool, Error> {
        let value = raw(self, key)?;
        if value.is_empty() {
            Ok(openpilot_params::metadata(key).and_then(|info| info.default) == Some("1"))
        } else {
            Ok(value == b"1")
        }
    }
    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Error> {
        match openpilot_params::Params::put_bool(self, key, value) {
            // Cython ignores the C++ putBool return code.
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
}

/// Preserve the source's Cython integer conversion for startup migrations too.
pub fn integer_value(key: &str, value: &[u8]) -> Result<i32, Error> {
    openpilot_beepd::integer(value).map_err(|source| Error::Integer {
        key: key.to_owned(),
        source,
    })
}

pub trait GpsPaths {
    fn exists(&mut self, path: &str) -> bool;
}
pub struct SystemGpsPaths;
impl GpsPaths for SystemGpsPaths {
    fn exists(&mut self, path: &str) -> bool {
        std::path::Path::new(path).exists()
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct State {
    pub started: bool,
    pub not_car: bool,
    pub hda1_ccnc: bool,
    pub bt2_due: bool,
    pub jetlink_available: bool,
}

pub use openpilot_ssikssik::peripherals::hda1_ccnc;

/// The owner of the OS update process supplies the monotonic clock and marker.
/// Never install, touch a slot, or read the live marker from a simulated run.
#[derive(Default)]
pub struct Bt2Schedule {
    next: Option<u64>,
    done: bool,
}
impl Bt2Schedule {
    pub fn due(&mut self, now_ms: u64, started: bool, running: bool, waiting: bool) -> bool {
        if started {
            self.next = None;
            return false;
        }
        if self.done {
            return false;
        }
        if running {
            return true;
        }
        if now_ms
            < *self
                .next
                .get_or_insert_with(|| now_ms.saturating_add(15_000))
        {
            return false;
        }
        self.next = Some(now_ms.saturating_add(120_000));
        self.done = !waiting;
        waiting
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Predicate {
    DriverView,
    NotCar,
    IsCar,
    Logging,
    Ublox,
    Joystick,
    NotJoystick,
    LongManeuver,
    LatManeuver,
    NotLongManeuver,
    QcomGps,
    Always,
    Onroad,
    Offroad,
    Updated,
    Jetlink,
    CcncLane,
    ObdBle,
    Bt2Migration,
    DriverMonitoring,
    DriverMonitoringModel,
    SignalObserver,
    RealityView,
    ShareData,
    WebRtc,
    C3xLite,
    ClusterHud,
    All(&'static [Predicate]),
    Any(&'static [Predicate]),
}

fn caught(result: Result<bool, Error>) -> Result<bool, Error> {
    match result {
        Err(Error::Parameter(_)) => Ok(false),
        other => other,
    }
}
fn ublox_available(paths: &mut impl GpsPaths) -> bool {
    paths.exists("/dev/ttyHS0") && !paths.exists("/persist/comma/use-quectel-gps")
}

impl Predicate {
    /// Evaluates the callback only. The manager owns enabled/not_run filtering.
    pub fn evaluate(
        self,
        state: State,
        params: &mut impl Parameters,
        paths: &mut impl GpsPaths,
    ) -> Result<bool, Error> {
        use Predicate::*;
        let State {
            started, not_car, ..
        } = state;
        Ok(match self {
            DriverView => started || params.get_bool("IsDriverViewEnabled")?,
            NotCar => started && not_car,
            IsCar => started && !not_car,
            Logging => {
                let run = !not_car || !params.get_bool("DisableLogging")?;
                started && run
            }
            Ublox => {
                let available = ublox_available(paths);
                if available != params.get_bool("UbloxAvailable")? {
                    params.put_bool("UbloxAvailable", available)?;
                }
                started && available
            }
            Joystick => started && params.get_bool("JoystickDebugMode")?,
            NotJoystick => started && !params.get_bool("JoystickDebugMode")?,
            LongManeuver => started && params.get_bool("LongitudinalManeuverMode")?,
            LatManeuver => started && params.get_bool("LateralManeuverMode")?,
            NotLongManeuver => started && !params.get_bool("LongitudinalManeuverMode")?,
            QcomGps => started && !ublox_available(paths),
            Always => true,
            Onroad => started,
            Offroad => !started,
            Updated => !started && params.get_bool("SoftwareMenu")?,
            Jetlink => params.get_bool("SsikssikJetlinkUSB")? && state.jetlink_available,
            ObdBle => started && params.get_bool("ObdBleDongle")?,
            CcncLane => {
                started
                    && state.hda1_ccnc
                    && matches!(params.get_int("CcncLaneTypeDetection")?, 1..=3)
            }
            Bt2Migration => !started && state.bt2_due,
            DriverMonitoring => started || params.get_bool("IsDriverViewEnabled")?,
            DriverMonitoringModel => {
                // A session pause idles inference in the model process; no on-road relaunch.
                (started && params.get_bool("DriverMonitoringEnabled")?)
                    || params.get_bool("IsDriverViewEnabled")?
            }
            // signal_color_shadow.requested(): the production flag is
            // signal_mode() > 0, i.e. SignalAssistMode 1 or 2. An unreadable
            // setting never starts the observer.
            SignalObserver => {
                started
                    && params
                        .get_int("SignalAssistMode")
                        .is_ok_and(|mode| mode == 1 || mode == 2)
            }
            RealityView => started && params.get_bool("RealityView")?,
            ShareData => started && params.get_bool("ShareData")?,
            WebRtc => params.get_bool("SsikssikVisionEnabled")?,
            C3xLite => started && params.get_bool("HardwareC3xLite")?,
            ClusterHud => {
                // Device tab master switch, on unless it was turned off.
                caught(params.get_int("ClusterHud").map(|value| value == 1))?
                    && params.get_bool_default("ExternalHudEnabled")?
            }
            All(predicates) => {
                for predicate in predicates {
                    if !predicate.evaluate(state, params, paths)? {
                        return Ok(false);
                    }
                }
                true
            }
            Any(predicates) => {
                for predicate in predicates {
                    if predicate.evaluate(state, params, paths)? {
                        return Ok(true);
                    }
                }
                false
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn external_hud_switch_stops_the_cluster_hud_only_when_explicitly_off() {
        let dir = tempfile::tempdir().unwrap();
        let mut params = openpilot_params::Params::open(dir.path(), "d").unwrap();
        params.put("ClusterHud", b"1").unwrap();
        let mut runs = |params: &mut openpilot_params::Params| {
            Predicate::ClusterHud
                .evaluate(State::default(), params, &mut SystemGpsPaths)
                .unwrap()
        };
        assert!(runs(&mut params));
        params.put_bool("ExternalHudEnabled", false).unwrap();
        assert!(!runs(&mut params));
        params.put_bool("ExternalHudEnabled", true).unwrap();
        assert!(runs(&mut params));
    }

    #[test]
    fn dm_model_stays_resident_for_session_pauses_only() {
        let dir = tempfile::tempdir().unwrap();
        let mut params = openpilot_params::Params::open(dir.path(), "d").unwrap();
        for started in [true, false] {
            let state = State {
                started,
                ..State::default()
            };
            for enabled in [true, false] {
                params.put_bool("DriverMonitoringEnabled", enabled).unwrap();
                for view in [true, false] {
                    params.put_bool("IsDriverViewEnabled", view).unwrap();
                    for paused in [true, false] {
                        params
                            .put_bool("DriverMonitoringSessionDisabled", paused)
                            .unwrap();
                        assert_eq!(
                            Predicate::DriverMonitoringModel
                                .evaluate(state, &mut params, &mut SystemGpsPaths)
                                .unwrap(),
                            (started && enabled) || view,
                        );
                    }
                }
            }
        }
    }
}
