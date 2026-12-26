//! Bounded source recovery orchestration. Only the prepared worker is handed over.
use crate::{
    recovery_policy::{Budget, Failure, Policy, State, MAX_INTERNAL_WORK, TASK_SECONDS},
    recovery_prepare::Preparation,
    recovery_task::{Health, Task, CANCELLED, INTERNAL_DELAYED},
    usb_model::UsbModel,
    Error,
};
use openpilot_usbgpu::model_delivery::failure;
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{atomic::Ordering, Arc},
};
pub const STATUS: &str = "/dev/shm/carrot-egpu-recovery.json";
pub const BUDGET: &str = "/dev/shm/carrot-egpu-recovery-budget.json";

pub struct Recovery {
    pub policy: Policy,
    preparation: Preparation,
    runtime_sha256: String,
    generic: bool,
    reconnect: crate::reconnect::Reconnect,
    manual: bool,
    task: Option<Task<UsbModel>>,
    task_started: f64,
    /// The running load was cancelled for a late internal model.
    interrupted: bool,
    health: Arc<Health>,
    status: PathBuf,
    budget: PathBuf,
    next_status: f64,
    last_wait_reason: Option<&'static str>,
    next_wait_log: f64,
}
impl Recovery {
    pub fn new(preparation: Preparation) -> Result<Self, Error> {
        Self::at(preparation, Path::new(STATUS), Path::new(BUDGET))
    }
    pub fn at(preparation: Preparation, status: &Path, budget: &Path) -> Result<Self, Error> {
        let saved = match fs::read(budget) {
            Ok(bytes) => Budget::parse(&bytes),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => Budget::default(),
            Err(_) => Budget::exhausted(),
        };
        let identity = &preparation.identity;
        let runtime_sha256 = identity["runtime"]["sha256"]
            .as_str()
            .or_else(|| identity["runtime_archive_sha256"].as_str())
            .unwrap_or("")
            .to_owned();
        let generic =
            identity["format"] == "comma-generic-onnx" || identity["kind"] == "native-generic-hcq";
        Ok(Self {
            policy: Policy::new(saved),
            preparation,
            runtime_sha256,
            generic,
            reconnect: crate::reconnect::Reconnect::new(status.with_extension("sock")),
            manual: false,
            task: None,
            task_started: 0.,
            interrupted: false,
            health: Arc::new(Health::default()),
            status: status.to_owned(),
            budget: budget.to_owned(),
            next_status: 0.,
            last_wait_reason: None,
            next_wait_log: 0.,
        })
    }
    fn save(&self) -> Result<(), Error> {
        write(&self.budget, &self.policy.budget)
    }
    pub(crate) fn initial_load_failed(&mut self, now: f64, detail: &str) -> Result<(), Error> {
        self.policy
            .completed(now, preparation_failure(detail, &self.runtime_sha256));
        self.save()?;
        self.event("startup_failed", detail);
        self.publish(now, true)
    }
    pub fn failed(&mut self, now: f64, detail: &str) -> Result<(), Error> {
        let rejected = self
            .preparation
            .model
            .parent()
            .is_none_or(|parent| parent.join("rejected").exists());
        self.policy.failed(
            now,
            retryable(detail, &self.runtime_sha256),
            rejected,
            self.generic,
        );
        if self.policy.state == State::Stopped {
            self.save()?;
        }
        self.event("fallback", detail);
        if self.policy.state == State::Waiting {
            self.event(
                "retry_scheduled",
                "USB present and healthy internal output for 3s",
            );
        }
        self.publish(now, true)
    }
    pub fn observe(
        &mut self,
        now: f64,
        published: bool,
        work: f64,
        dropped: bool,
    ) -> Result<(), Error> {
        let good = published
            && (0. ..=MAX_INTERNAL_WORK).contains(&work)
            && !dropped
            && self.policy.healthy(now);
        self.health.observe(good);
        let was_stopped = self.policy.state == State::Stopped;
        // A loaded startup worker waiting for handover is idle; only a load in
        // progress can delay the internal model.
        let loading = self
            .task
            .as_ref()
            .is_some_and(|task| !(task.hold && task.ready()));
        if self.policy.observe(now, published, work, dropped, loading) {
            // The load yields at once. Only a manual request ends here.
            let already = self
                .task
                .as_ref()
                .is_some_and(|task| task.cancelled.swap(true, Ordering::AcqRel));
            if self.manual {
                self.policy.stop("internal_delayed");
                if !was_stopped {
                    self.save()?;
                    self.event("retry_stopped", "internal_delayed");
                }
            } else if !already {
                self.interrupted = true;
                self.event("retry_cancelled", INTERNAL_DELAYED);
            }
        }
        Ok(())
    }
    pub fn tick(
        &mut self,
        now: f64,
        present: bool,
        may_join: bool,
        parked: bool,
    ) -> Result<Option<UsbModel>, Error> {
        let eligible = parked
            && present
            && self.generic
            && self.task.is_none()
            && matches!(self.policy.state, State::Idle | State::Stopped)
            && self.policy.healthy_for_preparation(now);
        let request = self.reconnect.requested(eligible);
        if let Some(task) = &self.task {
            if self.manual && !parked {
                task.cancelled.store(true, Ordering::Release);
                self.policy.stop("manual_cancelled");
            }
            if now - self.task_started >= TASK_SECONDS
                && !task.ready()
                && self.policy.state != State::Stopped
            {
                self.policy.stop("cleanup_timeout");
                task.cancelled.store(true, Ordering::Release);
                self.save()?;
            }
            if !present {
                task.cancelled.store(true, Ordering::Release);
            }
            if let Some(error) = task.outcome() {
                let interrupted = std::mem::take(&mut self.interrupted);
                let detail = match error {
                    Some(error) if !(interrupted && error == CANCELLED) => error,
                    None if !interrupted => "worker ended without handover".into(),
                    _ => INTERNAL_DELAYED.into(),
                };
                self.task = None;
                self.event("retry_failed", &detail);
                if self.manual {
                    self.manual = false;
                    self.policy.stop("manual_failed");
                } else {
                    self.policy
                        .completed(now, preparation_failure(&detail, &self.runtime_sha256));
                }
                self.save()?;
            } else if task.cancelled.load(Ordering::Acquire) {
                self.policy.state = if self.policy.budget.stopped {
                    State::Stopped
                } else {
                    State::Recovering
                };
            } else if task.ready() {
                if self.policy.state != State::Ready {
                    self.policy.state = State::Ready;
                    self.event(
                        "retry_ready",
                        "probe passed; waiting for handover permission",
                    );
                }
                if let Some(model) = (may_join && present && (!self.manual || parked))
                    .then(|| task.claim())
                    .flatten()
                {
                    self.task = None;
                    self.manual = false;
                    self.policy.state = State::Idle;
                    self.event("retry_selected", "prepared worker handed to modeld");
                    self.publish(now, true)?;
                    return Ok(Some(model));
                }
            }
        }
        let startup = !request && self.policy.starting();
        if request || self.policy.begin(now, present, self.task.is_some()) {
            self.manual = request;
            if request {
                self.policy.state = State::Recovering;
                self.policy.reason = "";
                self.event("manual_reconnect", "parked, controls off");
            }
            // Persist consumption before any preparer thread or child can start.
            self.save()?;
            let preparation = self.preparation.clone();
            let prepare = move |cancel| preparation.prepare(cancel, startup);
            self.task = Some(if startup {
                Task::start_held(Arc::clone(&self.health), prepare)
            } else {
                Task::start(Arc::clone(&self.health), prepare)
            });
            self.task_started = now;
            self.event("retry_started", "internal model remains active");
        }
        if self.policy.state == State::Waiting {
            let reason = if !present {
                "USB absent"
            } else if !self.policy.healthy_for_preparation(now) {
                "internal output not yet healthy for 3s"
            } else {
                "backoff delay"
            };
            if self.last_wait_reason != Some(reason) && now >= self.next_wait_log {
                self.event("retry_waiting", reason);
                self.last_wait_reason = Some(reason);
                self.next_wait_log = now + 5.;
            }
        }
        self.publish(now, false)?;
        Ok(None)
    }
    fn publish(&mut self, now: f64, force: bool) -> Result<(), Error> {
        if force || now >= self.next_status {
            write(
                &self.status,
                &serde_json::json!({"state":self.policy.state,"reason":self.policy.reason,"attempts":self.policy.budget.used(),
                "limit":self.policy.budget.limit(),"updated":now,"retry_in_seconds":(self.policy.next_attempt-now).max(0.).round()}),
            )?;
            self.next_status = now + 1.;
        }
        Ok(())
    }
    fn event(&self, event: &str, detail: &str) {
        eprintln!(
            "eGPU {}",
            serde_json::json!({"event":event,"model":self.preparation.model.parent().and_then(Path::file_name).and_then(|name|name.to_str()),
              "attempt":self.policy.budget.used(),"limit":self.policy.budget.limit(),"detail":detail,
              "retryable":retryable(detail,&self.runtime_sha256),"active_model":if event=="retry_selected" {"eGPU"} else {"internal"}})
        );
    }
}
fn write(path: &Path, value: &impl serde::Serialize) -> Result<(), Error> {
    let stage = path.with_extension(format!("tmp-{}", std::process::id()));
    fs::write(&stage, serde_json::to_vec(value)?)?;
    fs::rename(stage, path)?;
    Ok(())
}
#[must_use]
pub fn retryable(detail: &str, runtime: &str) -> bool {
    failure::gpu_transport_failure(detail)
        || failure::gpu_usb_link_failure(detail, runtime)
        || failure::gpu_unreachable(detail)
        || detail == "precompiled eGPU worker timed out"
}
#[must_use]
pub fn retryable_preparation(detail: &str, runtime: &str) -> bool {
    retryable(detail, runtime)
        || detail == "eGPU ready wait expired"
        || detail.strip_prefix("driving model contract: ")
            == Some(crate::recovery_prepare::LOW_MEMORY)
        || failure::gpu_worker_busy(detail)
        || failure::gpu_bootloader_timeout(detail, "load")
        || failure::gpu_mapping_timeout(detail, "load")
        || failure::gpu_reset_timeout(detail, "load")
        || failure::gpu_pcie_link_down(detail)
        || failure::gpu_upload_check_failure(detail)
}
#[must_use]
pub fn preparation_failure(detail: &str, runtime: &str) -> Failure {
    if detail == INTERNAL_DELAYED {
        Failure::Delayed
    } else if failure::gpu_pcie_link_down(detail) {
        Failure::Patient
    } else if retryable_preparation(detail, runtime) {
        Failure::Retryable
    } else {
        Failure::Permanent
    }
}
/// JetlinkJoinDriving: the peer may also join while driving straight and
/// steady: fresh controls, moving, the wheel within WARM_JOIN_STEER_DEG, no
/// blinker and no desire (lane change or turn). The runtime adds that its
/// shadow frames kept the peer's history warm.
pub const WARM_JOIN_STEER_DEG: f64 = 5.;
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn may_join_warm(
    enabled: bool,
    now: f64,
    valid: [bool; 3],
    received: [f64; 3],
    v_ego: f64,
    steering_angle_deg: f64,
    blinker: bool,
    desire: u8,
) -> bool {
    enabled
        && valid
            .into_iter()
            .zip(received)
            .all(|(valid, received)| valid && (0. ..0.25).contains(&(now - received)))
        && v_ego > 3.
        && steering_angle_deg.abs() < WARM_JOIN_STEER_DEG
        && !blinker
        && desire == 0
}
#[must_use]
pub fn may_join(
    now: f64,
    valid: [bool; 3],
    received: [f64; 3],
    standstill: bool,
    v_ego: f64,
    steering_pressed: bool,
) -> bool {
    valid
        .into_iter()
        .zip(received)
        .all(|(valid, received)| valid && (0. ..0.25).contains(&(now - received)))
        && ((standstill && v_ego.abs() < 0.01) || steering_pressed)
}

#[cfg(test)]
mod warm_join_tests {
    use super::{may_join_warm, retryable, retryable_preparation};

    #[test]
    fn manual_request_after_exhaustion_cannot_repeat_or_bypass_probe() {
        use super::{Preparation, Recovery, State};
        use std::{fs, os::unix::net::UnixDatagram, time::Duration};
        let dir = tempfile::tempdir_in("/tmp").unwrap();
        let status = dir.path().join("r.json");
        let budget = dir.path().join("budget");
        fs::write(&budget, r#"{"attempts":3,"stopped":true}"#).unwrap();
        let prep = Preparation {
            model: dir.path().join("model.pkl"),
            identity_file: dir.path().join("missing.json"),
            identity: serde_json::json!({"format":"comma-generic-onnx"}),
            camera: [1344, 760],
            worker: Default::default(),
            assets: Default::default(),
            asset_manifest_sha256: String::new(),
        };
        let mut recovery = Recovery::at(prep, &status, &budget).unwrap();
        recovery.policy.startup();
        for frame in 0..=65 {
            let now = f64::from(frame) * 0.05;
            recovery.observe(now, true, 0.02, false).unwrap();
            assert!(recovery.tick(now, true, true, false).unwrap().is_none());
        }
        let socket = status.with_extension("sock");
        assert!(!socket.exists());
        recovery.tick(3.26, true, true, true).unwrap();
        let tx = UnixDatagram::unbound().unwrap();
        tx.send_to(b"1", &socket).unwrap();
        assert!(recovery.tick(3.27, true, true, true).unwrap().is_none());
        assert_eq!(recovery.policy.state, State::Recovering);
        assert!(!socket.exists());
        for _ in 0..100 {
            std::thread::sleep(Duration::from_millis(5));
            assert!(recovery.tick(3.28, true, true, true).unwrap().is_none());
            if recovery.task.is_none() {
                break;
            }
        }
        assert_eq!(recovery.policy.state, State::Stopped);
        assert_eq!(recovery.policy.budget.attempts, 3);
        assert_eq!(recovery.policy.reason, "manual_failed");
    }

    #[test]
    fn only_link_down_is_patient() {
        use super::{preparation_failure, Failure};
        for (detail, expected) in [
            (
                "PCIe link not up (LTSSM=0x52), custom firmware not ready",
                Failure::Patient,
            ),
            ("eGPU ready wait expired", Failure::Retryable),
            ("internal model publication delayed", Failure::Delayed),
            ("F0 IN failed: -7", Failure::Retryable),
            (
                "libusb_open: Access denied (insufficient permissions)",
                Failure::Retryable,
            ),
            (
                "GPU did not return from mode-1 reset: timed out after 2000 ms (None != 4098)",
                Failure::Retryable,
            ),
            (super::CANCELLED, Failure::Permanent),
            ("precompiled PKL checksum mismatch", Failure::Permanent),
        ] {
            assert_eq!(preparation_failure(detail, ""), expected, "{detail}");
        }
        assert_eq!(
            openpilot_usbgpu::Error::Cancelled.to_string(),
            super::CANCELLED
        );
    }

    #[test]
    fn joins_warm_only_driving_straight_with_the_setting() {
        let ok = |enabled, v, angle, blinker, desire| {
            may_join_warm(enabled, 10., [true; 3], [9.9; 3], v, angle, blinker, desire)
        };
        assert!(ok(true, 25., 1.5, false, 0));
        assert!(!ok(false, 25., 1.5, false, 0), "setting off");
        assert!(!ok(true, 25., 8., false, 0), "in a curve");
        assert!(!ok(true, 25., 1.5, true, 0), "blinker");
        assert!(!ok(true, 25., 1.5, false, 3), "lane change desire");
        assert!(!ok(true, 1., 1.5, false, 0), "creeping");
        assert!(
            !may_join_warm(true, 10., [true; 3], [9.5; 3], 25., 1.5, false, 0),
            "stale controls"
        );
    }

    #[test]
    fn native_recovery_distinguishes_mapping_from_transport_errors() {
        let mapping = "flush_tlb timeout: timed out after 10000 ms (Some(0) != 1)";
        assert!(retryable_preparation(mapping, ""));
        assert!(retryable_preparation(
            "PCIe link not up (LTSSM=0x48), custom firmware not ready",
            ""
        ));
        assert!(!retryable(mapping, ""));
        for error in [
            "F3 PCIe power failed: Operation timed out",
            "F2 setup failed: Input/Output Error",
            "F0 IN failed: -7",
            "bulk IN failed: Operation timed out",
            "bulk OUT 0x02 failed after 1 attempts (0/262144 bytes): Pipe error",
            "bulk OUT 0x02 failed after 1 attempts (186368/262144 bytes): Input/Output Error",
        ] {
            assert!(retryable_preparation(error, ""));
            assert!(retryable(error, ""));
        }
        for error in [
            "bulk OUT 0x02 failed after 1 attempts (4096/4096 bytes): Pipe error",
            "bulk OUT 0x02 failed after 11 attempts (0/4096 bytes): Pipe error",
            "bulk OUT 0x02 failed after 1 attempts (0/0 bytes): Pipe error",
            "F0 IN failed: 4",
            "F0 OUT failed: -12",
            "F2 setup failed: checksum mismatch",
            "F3 PCIe power failed: Operation timed out\nchecksum mismatch",
            "bulk IN failed: checksum mismatch",
            "bulk IN failed: Operation timed out\nnon-finite model output",
            "flush_tlb timeout: timed out after 10000 ms (Some(0) != 1) extra",
            "precompiled PKL checksum mismatch",
        ] {
            assert!(!retryable_preparation(error, ""), "{error}");
        }
    }

    #[test]
    fn retryable_preparation_accepts_gpu_mapping_timeout() {
        let detail = "Traceback (most recent call last):\n  File \"amdgpu.py\", line 1\nTimeoutError: flush_tlb timeout. Timed out after 10000 ms, condition not met: 0 != 1\n";
        assert!(retryable_preparation(detail, ""));
        assert!(!retryable(detail, ""));
        assert!(retryable_preparation(
            "TimeoutError: flush_tlb timeout. Timed out after 5000 ms, condition not met: 1 != 0",
            ""
        ));
        assert!(!retryable_preparation(
            "TimeoutError: flush_tlb timeout. Timed out after 10000 ms, condition not met: 0 != 1\nValueError: corrupt weights",
            ""
        ));
        assert!(!retryable_preparation("ValueError: corrupt weights", ""));
    }
}
