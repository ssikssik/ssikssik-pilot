//! Isolated classical producer. The optional neural owner is selected separately.
use crate::{
    process::Process,
    scheduling, transport,
    worker::{self, Capture, CapturePolicy},
};
use openpilot_msgq::{VisionClient, VisionStream};
use openpilot_plannerd::signal::transport::Mode;
use serde_json::{json, Value};
use std::{
    fs::{self, OpenOptions},
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, Ordering},
    thread,
    time::Duration,
};
pub type Error = Box<dyn std::error::Error>;
pub const DIRECTORY: &str = "/data/signal-color-shadow";
#[derive(Debug)]
pub struct Config {
    pub directory: PathBuf,
    pub start: PathBuf,
    pub prepare: PathBuf,
    pub display: PathBuf,
    pub frames: Option<u64>,
    pub duration: Option<Duration>,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            directory: DIRECTORY.into(),
            start: transport::START_PATH.into(),
            prepare: transport::PREPARE_PATH.into(),
            display: transport::DISPLAY_PATH.into(),
            frames: None,
            duration: None,
        }
    }
}
/// Raw SignalAssistMode acquisition; shared by cached entry and fresh auto policy.
pub fn parameter_value(bytes: &[u8]) -> i64 {
    openpilot_beepd::integer(bytes).map(i64::from).unwrap_or(0)
}

pub fn monotonic_ns() -> u64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}
/// Log evidence of a move between the big core and the little cores.
pub(crate) fn placement_event(placement: &scheduling::Placement) -> Value {
    json!({"cpu_core":placement.core(),"cpu_limited":placement.cpu_limited(),"control_permission":false})
}
fn cpu() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::ProcessCPUTime);
    t.tv_sec as f64 + t.tv_nsec as f64 / 1e9
}
fn now() -> f64 {
    monotonic_ns() as f64 / 1e9
}
fn session() -> String {
    format!("{}:{}", std::process::id(), monotonic_ns())
}
fn flag(config: &Config, name: &str) -> Result<bool, Error> {
    crate::auto_runtime::flag(config, name)
}
/// Runtime entry only permits the production classical selection. Neural owners
/// must be executed through their verified provider boundary, never substituted.
pub fn run_classical(
    config: &Config,
    stop: &AtomicBool,
    mode: &mut impl FnMut() -> Mode,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    run_classical_selected(config, stop, mode, event)
}
/// Source automatic tracking child forces comparison even while neural_enabled
/// remains set. It must never enter CPU neural inference as a fallback.
pub fn run_classical_comparison(
    config: &Config,
    stop: &AtomicBool,
    mode: &mut impl FnMut() -> Mode,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    run_classical_selected(config, stop, mode, event)
}
fn run_classical_selected(
    config: &Config,
    stop: &AtomicBool,
    mode: &mut impl FnMut() -> Mode,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    if !mode().enabled() {
        return Ok(());
    }
    fs::create_dir_all(&config.directory)?;
    let lock = OpenOptions::new()
        .create(true)
        .truncate(true)
        .write(true)
        .open(config.directory.join("worker.lock"))?;
    match rustix::fs::flock(&lock, rustix::fs::FlockOperation::NonBlockingLockExclusive) {
        Ok(()) => {}
        Err(rustix::io::Errno::WOULDBLOCK) => return Ok(()),
        Err(e) => return Err(e.into()),
    }
    let mut placement = scheduling::Placement::new()?;
    openpilot_opencv_runtime::initialize(1)?;
    placement.apply()?;
    let fixture: Value =
        serde_json::from_str(include_str!("../../../upstream/signal-source.json"))?;
    let algorithm = fixture["files"]["tools/signal_analysis/signal_tracker.py"]["sha256"]
        .as_str()
        .ok_or("missing signal source identity")?;
    let comparison_selection = flag(config, "daytime_comparison_enabled")?;
    let mut last_file = 0.;
    let mut last_shadow_sig: Option<ShadowLogSignature> = None;
    let mut last_shadow_log = 0.;
    let mut tracker = Process::default();
    let mut paint_enabled = false;
    let mut next_paint_check = 0.;
    let paint_params = openpilot_params::Params::for_runtime().ok();
    let mut brake_observer = crate::lead_brake::runtime::Runtime::default();
    let mut wide = crate::wide::runtime::Runtime::default();
    let mut identity = session();
    let mut previous_view = None;
    let mut client = VisionClient::new("camerad", VisionStream::Road, true)?;
    let mut capture = CapturePolicy::default();
    let start = now();
    event(
        "signalTrackingShadowLoaded",
        json!({"mode":"tracking_observation","algorithm_sha256":algorithm,"runtime":"4.13.0","pid":std::process::id(),"max_hz":20,"target_cpu_duty":if placement.cpu_limited() {0.5} else {1.0},"cpu_core":placement.core(),"stream":"road","reference_width":1344,"reference_height":760,"control_permission":false,"assist_transport":false,"daytime_comparison":true,"revalidated":true,"single_tracker":true,"verified_lamps":true,"native_observer":true}),
    )?;
    let mut count = 0;
    while !stop.load(Ordering::Relaxed)
        && mode().enabled()
        && flag(config, "daytime_comparison_enabled")? == comparison_selection
        && config
            .duration
            .is_none_or(|limit| now() - start < limit.as_secs_f64())
        && config.frames.is_none_or(|limit| count < limit)
    {
        if placement.update() {
            event("signalPlacement", placement_event(&placement))?;
        }
        if !client.is_connected() {
            if !client.connect()? {
                tracker = Process::default();
                identity = session();
                thread::sleep(Duration::from_millis(200));
                continue;
            }
            if let Err(error) = wide.connect() {
                event("signalWideFailed", json!({"error":error.to_string()}))?;
            }
        }
        let Some(frame) = client.receive(Duration::from_millis(100))? else {
            tracker = Process::default();
            identity = session();
            continue;
        };
        let meta = *frame.metadata();
        let work_start = now();
        let cpu_start = cpu();
        let input_now = monotonic_ns();
        let (gap, reset) = match capture.receive(meta.frame_id, meta.timestamp_eof, input_now) {
            Capture::Duplicate => {
                thread::sleep(Duration::from_millis(5));
                continue;
            }
            Capture::Stale => {
                tracker = Process::default();
                identity = session();
                event(
                    "signalTrackingShadowSkipped",
                    json!({"frame_id":meta.frame_id,"timestamp_eof":meta.timestamp_eof,"reason":"stale_input","input_age_ms":(i128::from(input_now)-i128::from(meta.timestamp_eof)) as f64/1e6}),
                )?;
                thread::sleep(Duration::from_millis(50));
                continue;
            }
            Capture::Process { gap, reset } => (gap, reset),
        };
        let width = meta.width.try_into()?;
        let height = meta.height.try_into()?;
        let view = worker::RoadView::from_size(width, height);
        if previous_view.replace(view).is_some_and(|old| old != view) || reset {
            tracker = Process::default();
            identity = session();
        }
        let mut bytes = vec![0; meta.len];
        frame.copy_into(&mut bytes)?;
        let rgb = worker::copy_nv12_rgb(&bytes, width, height, meta.stride, meta.uv_offset)?;
        if frame.descriptor()?.buffer_frame_id != u64::from(meta.frame_id) {
            tracker = Process::default();
            identity = session();
            event(
                "signalTrackingShadowSkipped",
                json!({"frame_id":meta.frame_id,"timestamp_eof":meta.timestamp_eof,"reason":"buffer_reused_during_copy"}),
            )?;
            thread::sleep(Duration::from_millis(50));
            continue;
        }
        let result = tracker.process(&rgb, meta.timestamp_eof as f64 / 1e9, true)?;
        if work_start >= next_paint_check {
            paint_enabled = paint_params
                .as_ref()
                .is_some_and(|p| p.get_bool("SignalPaintStop").unwrap_or(false));
            next_paint_check = work_start + 0.5;
        }
        let paint = if paint_enabled
            && view.allows_assist()
            && mode().actuate()
            && result["tracks"].as_array().is_some_and(|t| {
                (2..=20).contains(&t.len())
                    && t.iter().filter(|v| v["state"] == "red").take(2).count() == 2
            }) {
            crate::paint::rows(&rgb.data)
        } else {
            None
        };
        let result_now = monotonic_ns();
        let fresh = worker::result_fresh(meta.timestamp_eof, result_now);
        let recorded_monotonic_ns = monotonic_ns();
        let work_ms = (now() - work_start) * 1000.;
        let cpu_ms = (cpu() - cpu_start) * 1000.;
        let start_guard_transport =
            view.allows_assist() && observation_requested(config, "start_guard_enabled", mode)?;
        let wide_tracks = wide.take(&identity, &result["tracks"]);
        let mut record = json!({"mode":"tracking_observation","algorithm_sha256":algorithm,"stream":"road","frame_id":meta.frame_id,"frame_gap":gap,"timestamp_eof":meta.timestamp_eof,"recorded_monotonic_ns":recorded_monotonic_ns,"reference_width":1344,"reference_height":760,"input_age_ms":(i128::from(input_now)-i128::from(meta.timestamp_eof)) as f64/1e6,"result_age_ms":(i128::from(result_now)-i128::from(meta.timestamp_eof)) as f64/1e6,"work_ms":work_ms,"cpu_ms":cpu_ms,"tracks":result["tracks"],"wide_tracks":wide_tracks,"daytime_comparison":true,"start_guard_transport":start_guard_transport,"assist_transport":false,"revalidated":true,"single_tracker":true,"verified_lamps":true,"session":identity,"prediction":if fresh{result["state"].clone()}else{json!("unknown")},"fresh":fresh,"reason":if fresh{result["reason"].clone()}else{json!("stale_result")},"control_permission":false});
        if let Some(rows) = paint {
            record["paint"] = json!(rows);
        }
        let log_now = now();
        let (log_shadow, next_sig) =
            should_log_shadow(&record, last_shadow_sig.as_ref(), last_shadow_log, log_now);
        last_shadow_sig = Some(next_sig);
        if log_shadow {
            event("signalTrackingShadow", record.clone())?;
            last_shadow_log = log_now;
        }
        publish_classical(config, view, &record, mode, event)?;
        if now() - last_file >= 1. {
            let temp = config.directory.join("tracking_latest.tmp");
            fs::write(&temp, serde_json::to_vec(&record)?)?;
            fs::rename(temp, config.directory.join("tracking_latest.json"))?;
            last_file = now();
        }
        brake_observer.update(
            crate::lead_brake::runtime::Frame {
                mode_enabled: view.allows_assist() && mode().enabled(),
                rgb: &rgb,
                frame_id: meta.frame_id,
                stamp: meta.timestamp_eof as f64 / 1e9,
                session: &identity,
                work_start,
            },
            event,
        );
        wide.update(
            start_guard_transport,
            &identity,
            meta.timestamp_eof,
            &result["tracks"],
            event,
        );
        count += 1;
        thread::sleep(Duration::from_secs_f64(worker::next_delay(
            now() - work_start,
            cpu() - cpu_start,
            placement.cpu_limited(),
        )));
    }
    Ok(())
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShadowLogSignature {
    pub session: String,
    pub prediction: String,
    pub raw_prediction: String,
    pub fresh: bool,
    pub reason: String,
    pub assist_transport: bool,
    pub start_guard_transport: bool,
    pub active_tracks: Vec<(String, String)>,
}

fn is_active_shadow_state(state: Option<&str>) -> bool {
    state.is_some_and(|value| !value.is_empty() && value != "unknown")
}

fn active_shadow_tracks(record: &Value) -> Vec<(String, String)> {
    let mut active = record
        .get("tracks")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|track| {
            let state = track.get("state").and_then(Value::as_str)?;
            if !is_active_shadow_state(Some(state)) {
                return None;
            }
            let id = match track.get("id") {
                Some(Value::Number(number)) => number.to_string(),
                Some(Value::String(text)) => text.clone(),
                _ => String::new(),
            };
            Some((id, state.to_owned()))
        })
        .collect::<Vec<_>>();
    active.sort();
    active
}

pub fn should_log_shadow(
    record: &Value,
    last_sig: Option<&ShadowLogSignature>,
    last_log_time: f64,
    now: f64,
) -> (bool, ShadowLogSignature) {
    const SHADOW_LOG_INTERVAL_S: f64 = 30.0;
    let prediction = record
        .get("prediction")
        .and_then(Value::as_str)
        .unwrap_or_default()
        .to_owned();
    let active_tracks = active_shadow_tracks(record);
    let active = is_active_shadow_state(Some(prediction.as_str()))
        || !active_tracks.is_empty()
        || record
            .get("wide_tracks")
            .and_then(Value::as_array)
            .is_some_and(|tracks| !tracks.is_empty());
    let sig = ShadowLogSignature {
        session: record
            .get("session")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_owned(),
        prediction,
        raw_prediction: record
            .get("raw_prediction")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_owned(),
        fresh: record
            .get("fresh")
            .and_then(Value::as_bool)
            .unwrap_or(false),
        reason: record
            .get("reason")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_owned(),
        assist_transport: record
            .get("assist_transport")
            .and_then(Value::as_bool)
            .unwrap_or(false),
        start_guard_transport: record
            .get("start_guard_transport")
            .and_then(Value::as_bool)
            .unwrap_or(false),
        active_tracks,
    };
    let emit = last_sig.is_none()
        || active
        || last_sig != Some(&sig)
        || (now - last_log_time) >= SHADOW_LOG_INTERVAL_S;
    if emit {
        (true, sig)
    } else {
        (false, last_sig.cloned().unwrap_or(sig))
    }
}

/// Production enable override; isolated paths retain their source file flags.
pub fn observation_requested(
    config: &Config,
    name: &str,
    mode: &mut impl FnMut() -> Mode,
) -> Result<bool, Error> {
    if config.directory == Path::new(DIRECTORY) {
        Ok(mode().enabled())
    } else {
        flag(config, name)
    }
}
/// Preserve source record/start/prepare/display phase reads. Disabled payloads
/// are not rendered, and independent publication errors cannot enable control.
pub fn publish_classical(
    config: &Config,
    view: worker::RoadView,
    record: &Value,
    mode: &mut impl FnMut() -> Mode,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    for (name, path, flag, render) in [
        (
            "signalStartObservationPublishFailed",
            &config.start,
            "start_guard_enabled",
            transport::start as fn(&Value) -> _,
        ),
        (
            "signalPrepareObservationPublishFailed",
            &config.prepare,
            "stop_prepare_enabled",
            transport::prepare as fn(&Value) -> _,
        ),
    ] {
        let outcome = (|| -> Result<(), Error> {
            if view.allows_assist() && observation_requested(config, flag, mode)? {
                transport::write(path, &render(record)?, 32768)?;
            }
            Ok(())
        })();
        if let Err(error) = outcome {
            event(name, json!({"error":error.to_string()}))?;
        }
    }
    // Source evaluates display_requested outside its exception handler.
    if observation_requested(config, "display_enabled", mode)? {
        if let Err(error) = transport::display(record)
            .and_then(|payload| transport::write(&config.display, &payload, 8192))
        {
            event(
                "signalDisplayPublishFailed",
                json!({"error":error.to_string()}),
            )?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::should_log_shadow;
    use serde_json::json;

    #[test]
    fn throttles_unchanged_empty_shadow_frames_and_logs_changes_tracks_and_heartbeats() {
        let idle = json!({
            "session": "s1",
            "prediction": "unknown",
            "fresh": true,
            "reason": "conflict_or_unconfirmed",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": [],
        });
        let (emit1, sig1) = should_log_shadow(&idle, None, 0.0, 10.0);
        assert!(emit1);
        let (emit2, sig2) = should_log_shadow(&idle, Some(&sig1), 10.0, 10.1);
        assert!(!emit2);
        assert!(!should_log_shadow(&idle, Some(&sig2), 10.0, 15.0).0);
        assert!(!should_log_shadow(&idle, Some(&sig2), 10.0, 39.9).0);
        let (emit3, _) = should_log_shadow(&idle, Some(&sig2), 10.0, 40.0);
        assert!(emit3);

        let with_active_track = json!({
            "session": "s1",
            "prediction": "unknown",
            "fresh": true,
            "reason": "conflict_or_unconfirmed",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": [{"id": 1, "state": "red"}],
        });
        let (emit_track, _) = should_log_shadow(&with_active_track, Some(&sig2), 10.0, 10.1);
        assert!(emit_track);

        let changed = json!({
            "session": "s1",
            "prediction": "green",
            "fresh": true,
            "reason": "agreeing_visible_tracks",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": [],
        });
        let (emit_change, _) = should_log_shadow(&changed, Some(&sig2), 10.0, 10.1);
        assert!(emit_change);
    }

    #[test]
    fn throttles_daytime_unknown_tracks_and_emits_active_transitions() {
        let idle = json!({
            "session": "s1",
            "prediction": "unknown",
            "fresh": true,
            "reason": "conflict_or_unconfirmed",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": [],
        });
        let (emit0, sig0) = should_log_shadow(&idle, None, 0.0, 10.0);
        assert!(emit0);

        let rejected_tracks = json!({
            "session": "s1",
            "prediction": "unknown",
            "fresh": true,
            "reason": "conflict_or_unconfirmed",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": [
                {
                    "id": 1,
                    "state": "unknown",
                    "observations": 1,
                    "seen_red": false,
                    "support_state": "unknown",
                    "support_count": 0,
                    "evidence": {"raw": "unknown", "source": "day_color_core", "green_rejected": "unlit_or_border"},
                },
                {
                    "id": 2,
                    "state": "unknown",
                    "observations": 1,
                    "seen_red": false,
                    "support_state": "red",
                    "support_count": 1,
                    "evidence": {"raw": "red", "source": "day_color_core"},
                },
                {"id": 3},
            ],
        });
        let (emit_rejected, sig_rejected) =
            should_log_shadow(&rejected_tracks, Some(&sig0), 10.0, 10.1);
        assert!(!emit_rejected);
        assert_eq!(sig_rejected, sig0);
        assert!(!should_log_shadow(&rejected_tracks, Some(&sig_rejected), 10.0, 15.0).0);
        assert!(!should_log_shadow(&rejected_tracks, Some(&sig_rejected), 10.0, 39.9).0);
        let (emit_rejected_hb, _) =
            should_log_shadow(&rejected_tracks, Some(&sig_rejected), 10.0, 40.0);
        assert!(emit_rejected_hb);

        let with_active_track = json!({
            "session": "s1",
            "prediction": "unknown",
            "fresh": true,
            "reason": "conflict_or_unconfirmed",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": [
                {"id": 1, "state": "unknown", "support_count": 0},
                {"id": 7, "state": "red", "observations": 3, "seen_red": true, "support_state": "red", "support_count": 3},
            ],
        });
        let (emit_active, sig_active) =
            should_log_shadow(&with_active_track, Some(&sig0), 10.0, 10.1);
        assert!(emit_active);
        let (emit_active_cont, sig_active2) =
            should_log_shadow(&with_active_track, Some(&sig_active), 10.1, 10.2);
        assert!(emit_active_cont);

        let (emit_clear, sig_clear) =
            should_log_shadow(&rejected_tracks, Some(&sig_active2), 10.2, 10.3);
        assert!(emit_clear);
        let (emit_after_clear, _) =
            should_log_shadow(&rejected_tracks, Some(&sig_clear), 10.3, 10.4);
        assert!(!emit_after_clear);

        let green_pred = json!({
            "session": "s1",
            "prediction": "green",
            "fresh": true,
            "reason": "agreeing_visible_tracks",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": [],
        });
        let (emit_pred, sig_pred) = should_log_shadow(&green_pred, Some(&sig_clear), 10.3, 10.4);
        assert!(emit_pred);
        let (emit_pred_cont, sig_pred2) =
            should_log_shadow(&green_pred, Some(&sig_pred), 10.4, 10.5);
        assert!(emit_pred_cont);
        let (emit_pred_clear, sig_pred_clear) =
            should_log_shadow(&idle, Some(&sig_pred2), 10.5, 10.6);
        assert!(emit_pred_clear);
        assert!(!should_log_shadow(&idle, Some(&sig_pred_clear), 10.6, 10.7).0);

        let raw_changed = json!({
            "session": "s1",
            "prediction": "unknown",
            "raw_prediction": "red",
            "fresh": true,
            "reason": "conflict_or_unconfirmed",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": rejected_tracks["tracks"],
        });
        let (emit_raw, sig_raw) =
            should_log_shadow(&raw_changed, Some(&sig_pred_clear), 10.6, 10.7);
        assert!(emit_raw);
        assert!(!should_log_shadow(&raw_changed, Some(&sig_raw), 10.7, 10.8).0);

        let stale = json!({
            "session": "s1",
            "prediction": "unknown",
            "fresh": false,
            "reason": "stale_result",
            "assist_transport": false,
            "start_guard_transport": true,
            "tracks": rejected_tracks["tracks"],
        });
        assert!(should_log_shadow(&stale, Some(&sig_pred_clear), 10.6, 10.7).0);
    }
}

#[cfg(test)]
mod road_view_tests {
    use super::*;

    #[test]
    fn only_native_road_frames_publish_assist_observations() -> Result<(), Error> {
        for (size, assist) in [(worker::FULL, false), ((1344, 760), true)] {
            let view = worker::RoadView::from_size(size.0, size.1);
            assert_eq!(view.allows_assist(), assist);
            let dir = tempfile::tempdir()?;
            let config = Config {
                display: dir.path().join("display.json"),
                start: dir.path().join("start.json"),
                prepare: dir.path().join("prepare.json"),
                ..Default::default()
            };
            let record = json!({"session":"test","frame_id":1,"timestamp_eof":1000000000,
                "tracks":[{"id":1,"box":[300,150,320,160],"age":0,"state":"red",
                "observations":4,"evidence":{"raw":"red"}}]});
            let check_display = || -> Result<(), Error> {
                let data: Value = serde_json::from_slice(&fs::read(&config.display)?)?;
                assert_eq!(data["tracks"][0]["state"], "red");
                assert_eq!(config.start.exists(), assist);
                Ok(())
            };
            publish_classical(
                &config,
                view,
                &record,
                &mut || Mode::Prepare,
                &mut |name, _| panic!("{name}"),
            )?;
            check_display()?;
            assert_eq!(config.prepare.exists(), assist);
            #[cfg(any(feature = "neural-ort", feature = "neural-qcom"))]
            {
                fs::remove_file(&config.display)?;
                if assist {
                    fs::remove_file(&config.start)?;
                    fs::remove_file(&config.prepare)?;
                }
                let mut neural = record.clone();
                neural["neural"] = json!(true);
                neural["backend"] = json!("cpu");
                crate::neural_runtime::publish(
                    &config,
                    view,
                    &neural,
                    &mut |_| Ok(true),
                    &mut |name, _| panic!("{name}"),
                )?;
                check_display()?;
                assert!(!config.prepare.exists());
            }
        }
        Ok(())
    }
}
