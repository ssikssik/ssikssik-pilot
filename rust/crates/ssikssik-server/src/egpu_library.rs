//! Model library API and offroad maintenance from carrot's
//! `server/features/egpu_model.py` (`api_library`, `library_maintenance`).
mod jetlink_catalog;
mod server_version;
use crate::http::{Body, RequestBody};
use http_body_util::BodyExt;
use hyper::{Method, Request, Response, StatusCode};
use openpilot_usbgpu::library::Library;
use std::path::Path;

pub const ROUTE: &str = "/api/egpu/model/library";
const PARK_REQUEST_PATH: &str = "/dev/shm/ssikssik-jetlink-request";

fn publish_park_request(path: &Path, now_ns: u64) -> bool {
    static SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let mut tmp = path.as_os_str().to_os_string();
    tmp.push(format!(
        ".{}.{}.tmp",
        std::process::id(),
        SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
    ));
    let tmp = std::path::PathBuf::from(tmp);
    if std::fs::write(&tmp, now_ns.to_string()).is_err() {
        let _ = std::fs::remove_file(&tmp);
        return false;
    }
    if std::fs::rename(&tmp, path).is_err() {
        let _ = std::fs::remove_file(&tmp);
        return false;
    }
    true
}

fn request_park_service(parked: bool, request_path: &Path) -> bool {
    if !parked {
        return false;
    }
    publish_park_request(request_path, openpilot_jetlink::now_ns())
}

pub fn monotonic() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}

/// jetlinkd's model cache (`JETLINK_MODEL_CACHE`), where the App pick lives.
fn jetlink_cache() -> std::path::PathBuf {
    std::env::var_os("JETLINK_MODEL_CACHE")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| std::path::PathBuf::from("/data/jetlink"))
}

/// A Jetlink App switches models whenever asked, so a choice made here is
/// handed to it as a pick at the next connection while parked instead of
/// waiting for a reboot (the eGPU keeps its next-boot rule).
fn pick_for_app(library: &Library, key: &str) -> Result<(), String> {
    let at = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_secs_f64();
    write_pick(library, key, at)
}

/// The pick an untouched model library stands for: the card shows its
/// choice (N16 by default) as the model, but no pick was sent until one was
/// made here, so an App with no model loaded waited forever ("No such file
/// or directory" from the missing link socket). Dated 1970, it is older than
/// any pick made in the App, so a model chosen there still wins.
pub fn ensure_default_app_pick(repository: &Path) {
    let cache = jetlink_cache();
    if cache.join(openpilot_jetlink::app_pick::FILE).exists() {
        return;
    }
    let library = Library::for_runtime(repository);
    let result = library
        .preferred()
        .map_err(|e| e.to_string())
        .and_then(|key| write_pick(&library, &key, 1.));
    if let Err(error) = result {
        eprintln!("model library: default App pick not saved: {error}");
    }
}

fn write_pick(library: &Library, key: &str, at: f64) -> Result<(), String> {
    let catalog = library.catalog().map_err(|e| e.to_string())?;
    if catalog.get(key).is_some_and(|entry| entry["egpu_only"] == true) {
        return Ok(());
    }
    let spec = library.model_spec(key).map_err(|e| e.to_string())?;
    let spec = openpilot_jetlink::model_spec::ModelSpec::parse(
        &serde_json::to_vec(&spec).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let pick = openpilot_jetlink::app_pick::AppPick {
        model: key.into(),
        name: catalog[key]["name"].as_str().unwrap_or(key).into(),
        url: library.onnx_url(key).map_err(|e| e.to_string())?,
        at,
        spec,
    };
    openpilot_jetlink::app_pick::write(&jetlink_cache(), &pick).map_err(|e| e.to_string())
}

/// The comma's own driving model (`InternalDrivingModel` = index here).
/// drivingd reads it when it starts, so a change applies from the next drive.
/// Keep in the order of drivingd's `internal_model::MODELS`.
const INTERNAL_KEY: &str = "InternalDrivingModel";
const INTERNAL_MODELS: [(&str, &str, &str); 7] = [
    ("cd210", "CD210", "driving-models"),
    ("cheddar", "Cheddar", "driving-models-cheddar"),
    ("popv2", "POPv2", "driving-models-popv2"),
    ("nd", "North Dakota", "driving-models-nd"),
    ("dtr6", "DTR6", "driving-models-dtr6"),
    ("scarab", "Scarab (1.0)", "driving-models-scarab"),
    ("k-model", "K-model Nav", "driving-models-k-model"),
];

fn internal_status(
    repository: &Path,
    params: Option<&openpilot_params::Params>,
) -> serde_json::Value {
    let read = |key| params.and_then(|params| params.get(key).ok().flatten());
    let value = read(INTERNAL_KEY).unwrap_or_default();
    let index = std::str::from_utf8(value.trim_ascii())
        .ok()
        .and_then(|text| text.parse::<usize>().ok())
        .filter(|index| *index < INTERNAL_MODELS.len())
        .unwrap_or(0);
    // What drivingd actually loaded on the last start: {selected, running,
    // error}. Missing until the first drive after the comma starts.
    let last = read("InternalDrivingModelStatus")
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
        .unwrap_or(serde_json::Value::Null);
    let models: Vec<_> = INTERNAL_MODELS
        .iter()
        .map(|&(id, name, directory)| {
            // A bundle that failed to unpack cannot run; the web marks it.
            let marker = if directory == "driving-models-scarab" {
                "graph.json"
            } else {
                "current.json"
            };
            let available = repository
                .join("rust/bin")
                .join(directory)
                .join(marker)
                .is_file();
            serde_json::json!({"id": id, "name": name, "available": available})
        })
        .collect();
    serde_json::json!({
        "selected": INTERNAL_MODELS[index].0,
        "models": models,
        "last": last,
    })
}

fn select_internal(params: &openpilot_params::Params, key: &str) -> Result<(), String> {
    let key = openpilot_ssikssik::internal_model_id(key);
    let index = INTERNAL_MODELS
        .iter()
        .position(|(id, _, _)| *id == key)
        .ok_or("unknown internal model")?;
    params
        .put(INTERNAL_KEY, index.to_string().as_bytes())
        .map_err(|error| error.to_string())
}

fn server_version_path() -> Option<std::path::PathBuf> {
    // jetlink_adapter.model_root() is separate from the eGPU and App caches.
    let root = if openpilot_hardware_info::paths::Platform::detect().agnos {
        std::path::PathBuf::from("/data")
    } else {
        openpilot_hardware_info::paths::Paths::default()
            .comma_home()
            .ok()?
            .into()
    };
    Some(root.join("media/0/models/jetlink/server-version.json"))
}

fn read_record(path: &Path) -> serde_json::Value {
    use std::io::Read;
    std::fs::File::open(path)
        .ok()
        .and_then(|file| serde_json::from_reader(file.take(65536)).ok())
        .unwrap_or_default()
}

fn jetpack_view(server: &Path) -> Option<serde_json::Value> {
    use openpilot_ssikssik::jetpack;
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()?
        .as_secs();
    let record = read_record(&server.with_file_name(jetpack::RECORD));
    jetpack::view(
        &record,
        &read_record(server),
        jetpack::requested(
            Path::new(jetpack::REQUEST_PATH),
            openpilot_jetlink::now_ns(),
        ),
        jetpack::declined(server, &record),
        now,
    )
}

/// Only leaves a request for the USB owner, which repeats every check.
fn request_jetpack(
    p: &openpilot_params::Params,
    parked: bool,
    view: Option<serde_json::Value>,
    server: &Path,
    path: &Path,
) -> Result<(), String> {
    use openpilot_ssikssik::jetpack;
    let enabled = p
        .get_bool(openpilot_ssikssik::USB)
        .map_err(|e| e.to_string())?;
    let offroad = p.get_bool("IsOffroad").map_err(|e| e.to_string())?
        && !p.get_bool("IsOnroad").map_err(|e| e.to_string())?;
    if !enabled || !(offroad || parked) {
        return Err("park before upgrading JetPack".into());
    }
    let Some(view) = view.filter(|view| view["can_start"] == true) else {
        return Err("JetPack upgrade is not available".into());
    };
    jetpack::decline(server, false).map_err(|e| e.to_string())?;
    let cellular = view["state"] == "confirm";
    jetpack::request(path, openpilot_jetlink::now_ns(), cellular).map_err(|e| e.to_string())
}

/// Allowed while driving too: it only stops something.
fn cancel_jetpack(view: Option<serde_json::Value>, server: &Path) -> Result<(), String> {
    if view.is_none_or(|view| view["can_cancel"] != true) {
        return Err("JetPack upgrade cannot be cancelled now".into());
    }
    openpilot_ssikssik::jetpack::decline(server, true).map_err(|e| e.to_string())
}

fn add_server_version(value: &mut serde_json::Value, path: Option<&Path>) {
    if value["orin_enabled"] == true {
        value["orin_server"] = server_version::read(path);
        if let Some(jetpack) = path.and_then(jetpack_view) {
            value["orin_jetpack"] = jetpack;
        }
    } else if let Some(fields) = value.as_object_mut() {
        fields.remove("orin_server");
        fields.remove("orin_jetpack");
    }
}

fn read_slot_sha(
    params: &openpilot_params::Params,
    key: &str,
) -> Result<Option<String>, String> {
    let Some(bytes) = params.get(key).map_err(|e| e.to_string())? else {
        return Ok(None);
    };
    let Ok(value) = serde_json::from_slice::<serde_json::Value>(&bytes) else {
        return Ok(None);
    };
    Ok(value["sha256"].as_str().map(str::to_owned))
}

fn read_boot_id(path: &Path) -> String {
    std::fs::read_to_string(path)
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "desktop".into())
}

fn selected_sha_with_additions(
    params: &openpilot_params::Params,
    additions: &[jetlink_catalog::Addition],
) -> Result<String, String> {
    if let Some(sha) = read_slot_sha(params, openpilot_ssikssik::ACTIVE)? {
        if openpilot_ssikssik::model(&sha).is_some_and(|m| m.0 == sha)
            || additions.iter().any(|row| row.sha == sha)
        {
            return Ok(sha);
        }
    }
    Ok(openpilot_ssikssik::catalog::FAIRY_SHA.to_owned())
}

fn requested_sha_with_additions(
    params: &openpilot_params::Params,
    additions: &[jetlink_catalog::Addition],
) -> Result<Option<String>, String> {
    let Some(sha) = read_slot_sha(params, openpilot_ssikssik::NEXT)? else {
        return Ok(None);
    };
    if openpilot_ssikssik::model(&sha).is_some_and(|m| m.0 == sha)
        || additions.iter().any(|row| row.sha == sha)
    {
        return Ok(Some(sha));
    }
    Ok(None)
}

fn merge_orin_additions(
    value: &mut serde_json::Value,
    params: &openpilot_params::Params,
    catalog_path: &Path,
) {
    use openpilot_jetlink::jetson_pick::{LS2_SHAS, N16_SHAS};

    let additions = jetlink_catalog::additions_from(catalog_path);
    let parallax_on = openpilot_ssikssik::catalog::parallax_graph_requested(params);
    let active = selected_sha_with_additions(params, &additions).ok();
    let requested = requested_sha_with_additions(params, &additions).ok().flatten();
    let next_model = if let Some(req) = requested {
        let effective = openpilot_ssikssik::catalog::effective_sha(params, &req);
        (active.as_deref() != Some(effective)).then(|| effective.to_owned())
    } else if active.as_deref() == Some(openpilot_ssikssik::catalog::SPRINGBOCK_SHA) && parallax_on
    {
        Some(openpilot_ssikssik::catalog::PARALLAX_SHA.to_owned())
    } else if active.as_deref() == Some(openpilot_ssikssik::catalog::PARALLAX_SHA) && !parallax_on {
        Some(openpilot_ssikssik::catalog::SPRINGBOCK_SHA.to_owned())
    } else {
        None
    };
    let include_parallax = active.as_deref() == Some(openpilot_ssikssik::catalog::PARALLAX_SHA)
        || next_model.as_deref() == Some(openpilot_ssikssik::catalog::PARALLAX_SHA)
        || (active.as_deref() == Some(openpilot_ssikssik::catalog::SPRINGBOCK_SHA) && parallax_on);
    // Match `openpilot/jetlink_models.py:available_models()` (`{**MODELS, **additions()}`)
    // in exact built-in + feed order so cached additions are never SHA-sorted by `BTreeMap`.
    let mut models = Vec::new();
    for &(sha, name, _) in openpilot_ssikssik::MODELS.iter() {
        models.push(serde_json::json!([sha, name, sha]));
        if include_parallax && sha == openpilot_ssikssik::catalog::SPRINGBOCK_SHA {
            models.push(serde_json::json!([
                openpilot_ssikssik::catalog::PARALLAX_SHA,
                openpilot_ssikssik::catalog::PARALLAX_NAME,
                openpilot_ssikssik::catalog::PARALLAX_SHA
            ]));
        }
    }
    for row in &additions {
        models.push(serde_json::json!([row.sha, row.name, row.sha]));
    }
    value["orin_models"] = serde_json::Value::Array(models);
    let nav = N16_SHAS.into_iter().chain(LS2_SHAS).collect::<Vec<_>>();
    value["orin_noo"] = serde_json::json!(nav);
    if let Some(active) = active {
        value["orin_model"] = serde_json::json!(active);
        value["orin_next_model"] = serde_json::json!(next_model);
    }
}

fn orin_status_with(
    value: &mut serde_json::Value,
    params: Option<&openpilot_params::Params>,
    parked: bool,
    catalog_path: &Path,
) {
    if let Some(p) = params {
        if openpilot_ssikssik::library(p, value, parked).is_ok() {
            merge_orin_additions(value, p, catalog_path);
            add_server_version(value, server_version_path().as_deref());
            return;
        }
    }
    value["orin_editable"] = false.into();
    value["orin_can_schedule"] = false.into();
    value["orin_enabled"] = false.into();
}

fn status_with_parked(
    library: &Library,
    repository: &Path,
    params: Option<&openpilot_params::Params>,
    parked: bool,
) -> serde_json::Value {
    let mut value = library
        .status(monotonic())
        .unwrap_or_else(|error| serde_json::json!({"error": error.to_string()}));
    value["internal_model"] = internal_status(repository, params);
    let catalog_path = library.storage.join(jetlink_catalog::FILE_NAME);
    orin_status_with(&mut value, params, parked, &catalog_path);
    let cache = jetlink_cache();
    if let Some(pick) = openpilot_jetlink::app_pick::read(&cache) {
        let failed = openpilot_jetlink::app_pick::current(&cache).is_none();
        value["app_pick"] =
            serde_json::json!({"model": pick.model, "sha256": pick.spec.sha256, "failed": failed});
    }
    value
}

/// `model_library.status()` for the status payload, with the App pick.
pub fn status(repository: &Path) -> serde_json::Value {
    let library = Library::for_runtime(repository);
    let params = openpilot_params::Params::for_runtime().ok();
    status_with_parked(
        &library,
        repository,
        params.as_ref(),
        openpilot_jetlink::park::in_park(),
    )
}

fn reply(code: StatusCode, value: serde_json::Value) -> Response<Body> {
    let mut response = Response::new(Body::from(value.to_string()));
    *response.status_mut() = code;
    response.headers_mut().insert(
        hyper::header::CONTENT_TYPE,
        hyper::header::HeaderValue::from_static("application/json; charset=utf-8"),
    );
    response
}

fn handle_action(
    library: &Library,
    repository: &Path,
    params: Result<&openpilot_params::Params, &str>,
    bytes: &[u8],
) -> Result<serde_json::Value, String> {
    handle_action_with(
        library,
        repository,
        params,
        bytes,
        openpilot_jetlink::park::in_park(),
        Path::new(PARK_REQUEST_PATH),
    )
}

fn handle_action_with(
    library: &Library,
    repository: &Path,
    params: Result<&openpilot_params::Params, &str>,
    bytes: &[u8],
    parked: bool,
    park_request_path: &Path,
) -> Result<serde_json::Value, String> {
    let body: serde_json::Value =
        serde_json::from_slice(bytes).map_err(|_| "invalid model action")?;
    let fields = body.as_object().ok_or("invalid model action")?;
    if fields.len() != 2 || !fields.contains_key("action") || !fields.contains_key("model") {
        return Err("invalid model action".into());
    }
    let key = body["model"].as_str().unwrap_or_default();
    let params_opt = params.ok();
    if body["action"] == "jetpack" || body["action"] == "jetpack_cancel" {
        if key != openpilot_ssikssik::jetpack::TARGET {
            return Err("unknown JetPack version".into());
        }
        let p = params.map_err(str::to_owned)?;
        let server = server_version_path().ok_or("Jetson has not connected")?;
        let view = jetpack_view(&server);
        if body["action"] == "jetpack_cancel" {
            cancel_jetpack(view, &server)?;
        } else {
            let request = Path::new(openpilot_ssikssik::jetpack::REQUEST_PATH);
            request_jetpack(p, parked, view, &server, request)?;
            request_park_service(parked, park_request_path);
        }
        return Ok(serde_json::json!({
            "ok": true,
            "library": status_with_parked(library, repository, Some(p), parked),
        }));
    }
    if body["action"] == "orin" || body["action"] == "orin_usb" {
        let p = params.map_err(str::to_owned)?;
        if body["action"] == "orin_usb" {
            let enabled = body["model"].as_bool().ok_or("invalid Jetlink setting")?;
            let offroad = p.get_bool("IsOffroad").map_err(|e| e.to_string())?
                && !p.get_bool("IsOnroad").map_err(|e| e.to_string())?;
            if !offroad && !parked {
                return Err("park before changing Jetlink USB".into());
            }
            p.put_bool(openpilot_ssikssik::USB, enabled)
                .map_err(|e| e.to_string())?;
            if enabled {
                request_park_service(parked, park_request_path);
            }
        } else {
            let catalog_path = library.storage.join(jetlink_catalog::FILE_NAME);
            let additions = jetlink_catalog::additions_from(&catalog_path);
            let current = selected_sha_with_additions(p, &additions)?;
            let target_sha = if let Some(target) = openpilot_ssikssik::model(key) {
                if !openpilot_ssikssik::schedule(p, key).map_err(|e| e.to_string())? {
                    return Err("enable Jetlink USB and select a listed model".into());
                }
                target.0.to_owned()
            } else if let Some(extra) = additions.iter().find(|row| row.sha == key) {
                let enabled = p
                    .get_bool(openpilot_ssikssik::USB)
                    .map_err(|e| e.to_string())?;
                let can_schedule = p.get_bool("IsOffroad").map_err(|e| e.to_string())?
                    || p.get_bool("IsOnroad").map_err(|e| e.to_string())?;
                if !enabled || !can_schedule {
                    return Err("enable Jetlink USB and select a listed model".into());
                }
                let payload = serde_json::to_vec(&serde_json::json!({
                    "sha256": extra.sha,
                    "boot": read_boot_id(&library.boot_id_path),
                }))
                .map_err(|e| e.to_string())?;
                p.put(openpilot_ssikssik::NEXT, &payload)
                    .map_err(|e| e.to_string())?;
                extra.sha.clone()
            } else {
                return Err("enable Jetlink USB and select a listed model".into());
            };
            if current == openpilot_ssikssik::catalog::effective_sha(p, &target_sha) {
                // Re-selecting the active model must wake the parked worker even without a slot change.
                request_park_service(parked, park_request_path);
            }
        }
        return Ok(serde_json::json!({
            "ok": true,
            "library": status_with_parked(library, repository, Some(p), parked),
        }));
    }
    let catalog_path = library.storage.join(jetlink_catalog::FILE_NAME);
    if body["action"] == "select_internal" {
        library.select_internal(key).map_err(|e| e.to_string())?;
        let mut status = library.status(monotonic()).map_err(|e| e.to_string())?;
        status["internal_model"] = internal_status(repository, params_opt);
        orin_status_with(&mut status, params_opt, parked, &catalog_path);
        return Ok(serde_json::json!({"ok": true, "library": status}));
    }
    if body["action"] == "internal" {
        let key = openpilot_ssikssik::internal_model_id(key);
        if !INTERNAL_MODELS.iter().any(|(id, _, _)| *id == key) {
            return Err("unknown internal model".into());
        }
        let p = params.map_err(str::to_owned)?;
        if key == "k-model" && !library.internal_packaged(key) {
            return Err("K-model Nav is not packaged".into());
        }
        select_internal(p, key)?;
        let mut status = library.status(monotonic()).map_err(|e| e.to_string())?;
        status["internal_model"] = internal_status(repository, Some(p));
        orin_status_with(&mut status, Some(p), parked, &catalog_path);
        return Ok(serde_json::json!({"ok": true, "library": status}));
    }
    let available = library.available().map_err(|e| e.to_string())?;
    if body["action"] != "select" || !available.contains_key(key) {
        return Err("unknown model action".into());
    }
    library.select(key).map_err(|e| e.to_string())?;
    let app_pick = pick_for_app(library, key);
    if let Err(error) = &app_pick {
        eprintln!("model library: App pick not saved: {error}");
    }
    let mut status = library.status(monotonic()).map_err(|e| e.to_string())?;
    status["internal_model"] = internal_status(repository, params_opt);
    orin_status_with(&mut status, params_opt, parked, &catalog_path);
    if app_pick.is_ok() && available[key]["egpu_only"] != true {
        status["app_pick"] = serde_json::json!({"model": key});
    }
    Ok(serde_json::json!({"ok": true, "library": status, "app_pick_error": app_pick.err()}))
}

pub async fn handle(request: Request<RequestBody>, repository: &Path) -> Response<Body> {
    if request.method() != Method::POST {
        return reply(
            StatusCode::METHOD_NOT_ALLOWED,
            serde_json::json!({"ok": false, "error": "405"}),
        );
    }
    let Ok(collected) = request.into_body().collect().await else {
        return reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": "invalid body"}),
        );
    };
    let bytes = collected.to_bytes();
    let repository = repository.to_owned();
    let result = tokio::task::spawn_blocking(move || -> Result<serde_json::Value, String> {
        let library = Library::for_runtime(&repository);
        let params = openpilot_params::Params::for_runtime().map_err(|e| e.to_string());
        handle_action(
            &library,
            &repository,
            params.as_ref().map_err(String::as_str),
            &bytes,
        )
    })
    .await;
    match result {
        Ok(Ok(value)) => reply(StatusCode::OK, value),
        Ok(Err(error)) => reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": error}),
        ),
        Err(error) => reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": error.to_string()}),
        ),
    }
}

/// `library_maintenance`: apply catalog retirements and refresh Jetlink model additions every 30 s offroad.
pub fn start_maintenance(repository: &Path, params: Option<openpilot_params::Params>) {
    let Some(params) = params else {
        return;
    };
    let library = Library::for_runtime(repository);
    let _ = std::thread::Builder::new()
        .name("model-library".into())
        .spawn(move || {
            let mut catalog =
                jetlink_catalog::Refresher::new(library.storage.join(jetlink_catalog::FILE_NAME));
            loop {
                let offroad = || {
                    params.get_bool("IsOffroad").unwrap_or(false)
                        && !params.get_bool("IsOnroad").unwrap_or(false)
                };
                library.reconcile_retired(&offroad);
                let parked = || {
                    (offroad() || openpilot_jetlink::park::in_park())
                        && params.get_bool(openpilot_ssikssik::USB).unwrap_or(false)
                };
                catalog.refresh(&parked);
                std::thread::sleep(std::time::Duration::from_secs(30));
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_library() -> (tempfile::TempDir, Library, std::path::PathBuf) {
        let dir = tempfile::tempdir().unwrap();
        let repo = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../..")).to_path_buf();
        let mut library = Library::for_runtime(&repo);
        library.storage = dir.path().join("models");
        library.boot_id_path = dir.path().join("boot_id");
        std::fs::write(&library.boot_id_path, "boot-test\n").unwrap();
        // Every internal model packaged; the package names no default (Scarab).
        library.binaries = dir.path().join("bin");
        for (_, _, directory) in INTERNAL_MODELS {
            let marker = if directory == "driving-models-scarab" {
                "graph.json"
            } else {
                "current.json"
            };
            std::fs::create_dir_all(library.binaries.join(directory)).unwrap();
            std::fs::write(library.binaries.join(directory).join(marker), "{}").unwrap();
        }
        (dir, library, repo)
    }

    #[test]
    fn chestnut_only_selection_skips_app_pick() {
        let (_dir, library, repo) = test_library();
        for id in ["cinque-v3", "mdm-retrained", "md-v3-egpu"] {
            let request = serde_json::json!({"action": "select", "model": id}).to_string();
            let reply = handle_action_with(
                &library,
                &repo,
                Err("no params"),
                request.as_bytes(),
                false,
                &_dir.path().join("park-request"),
            )
            .unwrap();
            assert_eq!(reply["library"]["selected"], id);
            assert!(reply["app_pick_error"].is_null());
            assert!(reply["library"]["app_pick"].is_null());
        }
    }

    #[test]
    fn internal_models_match_drivingd_order_and_scarab_marker() {
        assert_eq!(
            INTERNAL_MODELS,
            [
                ("cd210", "CD210", "driving-models"),
                ("cheddar", "Cheddar", "driving-models-cheddar"),
                ("popv2", "POPv2", "driving-models-popv2"),
                ("nd", "North Dakota", "driving-models-nd"),
                ("dtr6", "DTR6", "driving-models-dtr6"),
                ("scarab", "Scarab (1.0)", "driving-models-scarab"),
                ("k-model", "K-model Nav", "driving-models-k-model"),
            ]
        );
        let dir = tempfile::tempdir().unwrap();
        let bin = dir.path().join("rust/bin");
        std::fs::create_dir_all(bin.join("driving-models-dtr6")).unwrap();
        std::fs::write(bin.join("driving-models-dtr6/current.json"), "{}").unwrap();
        std::fs::create_dir_all(bin.join("driving-models-scarab")).unwrap();
        std::fs::write(bin.join("driving-models-scarab/current.json"), "{}").unwrap();

        let status = internal_status(dir.path(), None);
        let models = status["models"].as_array().unwrap();
        let find = |id: &str| models.iter().find(|m| m["id"] == id).unwrap();
        assert_eq!(find("dtr6")["name"], "DTR6");
        assert_eq!(find("dtr6")["available"], true);
        assert_eq!(find("scarab")["name"], "Scarab (1.0)");
        assert_eq!(find("scarab")["available"], false);

        std::fs::write(bin.join("driving-models-scarab/graph.json"), "{}").unwrap();
        let status = internal_status(dir.path(), None);
        let models = status["models"].as_array().unwrap();
        let scarab = models.iter().find(|m| m["id"] == "scarab").unwrap();
        assert_eq!(scarab["available"], true);
    }

    #[test]
    fn select_internal_and_legacy_internal_actions_support_scarab_and_dtr6() {
        let (dir, library, repo) = test_library();
        let params = openpilot_params::Params::open(&dir.path().join("params"), "d").unwrap();

        for (key, name) in [
            ("cd210", "CD210"),
            ("cheddar", "Cheddar"),
            ("scarab", "Scarab (1.0)"),
            ("dtr6", "DTR6"),
            ("k-model", "K-model Nav"),
        ] {
            let body = serde_json::json!({"action": "select_internal", "model": key}).to_string();
            let reply = handle_action(&library, &repo, Ok(&params), body.as_bytes()).unwrap();
            assert_eq!(reply["ok"], true);
            assert_eq!(library.internal_selected(), key);
            assert_eq!(library.internal_effective_id(), "scarab");
            let selection = &reply["library"]["internal_selection"];
            assert_eq!(selection["selected"], key);
            assert_eq!(selection["effective"], "scarab");
            let change = if key == "scarab" { "" } else { "ready" };
            assert_eq!(selection["change"], change);
            assert_eq!(selection["reboot_required"], false);
            assert_eq!(reply["library"]["internal"], "Scarab (1.0)");
            let row = selection["models"]
                .as_array()
                .unwrap()
                .iter()
                .find(|m| m["id"] == key)
                .unwrap();
            assert_eq!(row["name"], name);
        }

        // select_internal does not require Params to save internal-selection.json.
        let body = serde_json::json!({"action": "select_internal", "model": "cd210"}).to_string();
        let reply =
            handle_action(&library, &repo, Err("params unavailable"), body.as_bytes()).unwrap();
        assert_eq!(reply["ok"], true);
        assert_eq!(reply["library"]["internal_selection"]["selected"], "cd210");

        for (key, expected_index, id) in [
            ("scarab", b"5".as_slice(), "scarab"),
            ("springbock", b"5".as_slice(), "scarab"),
            ("dtr6", b"4".as_slice(), "dtr6"),
            ("k-model", b"6".as_slice(), "k-model"),
        ] {
            let body = serde_json::json!({"action": "internal", "model": key}).to_string();
            let reply = handle_action(&library, &repo, Ok(&params), body.as_bytes()).unwrap();
            assert_eq!(reply["ok"], true);
            assert_eq!(
                params.get(INTERNAL_KEY).unwrap().as_deref(),
                Some(expected_index)
            );
            assert_eq!(reply["library"]["internal_model"]["selected"], id);
        }

        // A package without Scarab refuses to save it for the next boot.
        std::fs::remove_file(library.binaries.join("driving-models-scarab/graph.json")).unwrap();
        let body = serde_json::json!({"action": "select_internal", "model": "scarab"}).to_string();
        assert!(handle_action(&library, &repo, Ok(&params), body.as_bytes()).is_err());

        for bad in [
            serde_json::json!({"action": "select_internal", "model": "unknown"}),
            serde_json::json!({"action": "select_internal", "model": "../cd210"}),
            serde_json::json!({"action": "select_internal", "model": "popv2"}),
            serde_json::json!({"action": "select_internal", "model": null}),
            serde_json::json!({"action": "internal", "model": "unknown"}),
            serde_json::json!({"action": "delete", "model": "scarab"}),
        ] {
            assert!(handle_action(&library, &repo, Ok(&params), bad.to_string().as_bytes()).is_err());
        }
    }

    #[test]
    fn jetpack_request_needs_usb_park_and_an_available_upgrade() {
        let temp = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(temp.path(), "d").unwrap();
        let path = temp.path().join("request");
        let server = temp.path().join("server-version.json");
        let ready = || Some(serde_json::json!({"state": "available", "can_start": true}));
        params.put_bool("IsOffroad", false).unwrap();
        params.put_bool("IsOnroad", true).unwrap();
        params.put_bool(openpilot_ssikssik::USB, false).unwrap();
        assert!(request_jetpack(&params, true, ready(), &server, &path).is_err());
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();
        assert!(request_jetpack(&params, false, ready(), &server, &path).is_err());
        assert!(request_jetpack(&params, true, None, &server, &path).is_err());
        let busy = Some(serde_json::json!({"can_start": false}));
        assert!(request_jetpack(&params, true, busy, &server, &path).is_err());
        assert!(!path.exists());
        request_jetpack(&params, true, ready(), &server, &path).unwrap();
        let now = openpilot_jetlink::now_ns();
        use openpilot_ssikssik::jetpack;
        assert!(jetpack::requested(&path, now) && !jetpack::accepted_cellular(&path, now));
        let record = serde_json::json!({"phase": "confirm"});
        let ask = || Some(serde_json::json!({"state": "confirm", "can_start": true, "can_cancel": true}));
        assert!(cancel_jetpack(ready(), &server).is_err());
        assert!(!jetpack::declined(&server, &record));
        cancel_jetpack(ask(), &server).unwrap();
        assert!(jetpack::declined(&server, &record));
        request_jetpack(&params, true, ask(), &server, &path).unwrap();
        assert!(jetpack::accepted_cellular(&path, openpilot_jetlink::now_ns()));
        assert!(!jetpack::declined(&server, &record));
        params.put_bool("IsOffroad", true).unwrap();
        params.put_bool("IsOnroad", false).unwrap();
        request_jetpack(&params, false, ready(), &server, &path).unwrap();
    }

    #[test]
    fn jetpack_row_follows_the_two_saved_reports() {
        let temp = tempfile::tempdir().unwrap();
        let server = temp.path().join("server-version.json");
        let mut library = serde_json::json!({"orin_enabled": true});
        add_server_version(&mut library, Some(&server));
        assert!(library.get("orin_jetpack").is_none());
        std::fs::write(&server, r#"{"version":"0.11.2-ssikssik-0.9.4e","checked":1}"#).unwrap();
        std::fs::write(
            temp.path().join("jetpack.json"),
            r#"{"l4t":"39.2.1","phase":"failed","error":"space","checked":1}"#,
        )
        .unwrap();
        add_server_version(&mut library, Some(&server));
        assert_eq!(library["orin_jetpack"]["version"], "7.2.1");
        assert_eq!(library["orin_jetpack"]["error"], "space");
        library["orin_enabled"] = false.into();
        add_server_version(&mut library, Some(&server));
        assert!(library.get("orin_jetpack").is_none());
    }

    #[test]
    fn orin_usb_enable_in_park_requests_service_window() {
        let (dir, library, repo) = test_library();
        let params = openpilot_params::Params::open(&dir.path().join("params"), "d").unwrap();
        let request_path = dir.path().join("ssikssik-jetlink-request");
        params.put_bool("IsOnroad", true).unwrap();

        let enable = serde_json::json!({"action": "orin_usb", "model": true}).to_string();
        let disable = serde_json::json!({"action": "orin_usb", "model": false}).to_string();

        // Onroad and not parked: rejected without modifying USB or writing a request.
        assert!(handle_action_with(
            &library,
            &repo,
            Ok(&params),
            enable.as_bytes(),
            false,
            &request_path,
        )
        .is_err());
        assert!(!params.get_bool(openpilot_ssikssik::USB).unwrap());
        assert!(!request_path.exists());

        // Onroad while parked: enables USB and publishes monotonic ns park request.
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            enable.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert_eq!(reply["library"]["orin_enabled"], true);
        assert_eq!(reply["library"]["orin_editable"], true);
        assert!(params.get_bool(openpilot_ssikssik::USB).unwrap());
        let token: u64 = std::fs::read_to_string(&request_path)
            .unwrap()
            .trim()
            .parse()
            .unwrap();
        assert!(token > 0);

        // Disabling USB while parked must not publish a park service request.
        std::fs::remove_file(&request_path).unwrap();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            disable.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert!(!params.get_bool(openpilot_ssikssik::USB).unwrap());
        assert!(!request_path.exists());

        // Offroad without park window: enables USB without publishing a park request.
        params.put_bool("IsOnroad", false).unwrap();
        params.put_bool("IsOffroad", true).unwrap();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            enable.as_bytes(),
            false,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert!(params.get_bool(openpilot_ssikssik::USB).unwrap());
        assert!(!request_path.exists());
    }

    #[test]
    fn orin_reselecting_active_model_in_park_requests_service_window() {
        let (dir, library, repo) = test_library();
        let params = openpilot_params::Params::open(&dir.path().join("params"), "d").unwrap();
        let request_path = dir.path().join("ssikssik-jetlink-request");
        params.put_bool("IsOnroad", true).unwrap();
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();

        let default_model = openpilot_ssikssik::model("default").unwrap();
        let other_model = openpilot_ssikssik::model("n16-kr-v8").unwrap();
        assert_ne!(default_model.0, other_model.0);

        // Selecting a different model schedules NEXT without requesting a park retry.
        let pick_other = serde_json::json!({"action": "orin", "model": "n16-kr-v8"}).to_string();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_other.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert_eq!(reply["library"]["orin_next_model"], other_model.0);
        assert!(!request_path.exists());

        // Re-selecting the active model when not parked must not write a park request.
        let pick_default_alias =
            serde_json::json!({"action": "orin", "model": "default"}).to_string();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_default_alias.as_bytes(),
            false,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert!(!request_path.exists());

        // Re-selecting the active model by alias while parked publishes a park request.
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_default_alias.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        let token: u64 = std::fs::read_to_string(&request_path)
            .unwrap()
            .trim()
            .parse()
            .unwrap();
        assert!(token > 0);

        // Re-selecting the active model by full SHA while parked also publishes a park request.
        std::fs::remove_file(&request_path).unwrap();
        let pick_default_sha =
            serde_json::json!({"action": "orin", "model": default_model.0}).to_string();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_default_sha.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        let token: u64 = std::fs::read_to_string(&request_path)
            .unwrap()
            .trim()
            .parse()
            .unwrap();
        assert!(token > 0);

        // Active non-default model re-selection also triggers a park request; disabled USB rejects.
        std::fs::remove_file(&request_path).unwrap();
        params
            .put(
                openpilot_ssikssik::ACTIVE,
                serde_json::json!({"sha256": other_model.0, "displayName": other_model.1})
                    .to_string()
                    .as_bytes(),
            )
            .unwrap();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_other.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert!(request_path.exists());

        std::fs::remove_file(&request_path).unwrap();
        params.put_bool(openpilot_ssikssik::USB, false).unwrap();
        assert!(handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_other.as_bytes(),
            true,
            &request_path,
        )
        .is_err());
        assert!(!request_path.exists());
    }

    #[test]
    fn cached_jetlink_catalog_additions_merge_into_status_and_orin_selection() {
        let (dir, library, repo) = test_library();
        let params = openpilot_params::Params::open(&dir.path().join("params"), "d").unwrap();
        let request_path = dir.path().join("ssikssik-jetlink-request");
        params.put_bool("IsOffroad", true).unwrap();
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();

        let first_sha = "ee".repeat(32);
        let extra_sha = "33".repeat(32);
        let mut rows = jetlink_catalog::tests::builtin_rows();
        rows.push(jetlink_catalog::tests::valid_addition_row(
            &first_sha,
            "Winter Drive",
            None,
        ));
        rows.push(jetlink_catalog::tests::valid_addition_row(
            &extra_sha,
            "Autumn Drive",
            Some("3f1a78e6-9a79-4d85-b796-1cd573bd5a3a/32768"),
        ));
        std::fs::create_dir_all(&library.storage).unwrap();
        std::fs::write(
            library.storage.join(jetlink_catalog::FILE_NAME),
            serde_json::to_vec(&rows).unwrap(),
        )
        .unwrap();

        // /api/egpu/model library status merges validated additions in feed order after built-ins.
        let status = status_with_parked(&library, &repo, Some(&params), false);
        let orin_models = status["orin_models"].as_array().unwrap();
        assert_eq!(orin_models.len(), openpilot_ssikssik::MODELS.len() + 2);
        let nav = status["orin_noo"].as_array().unwrap();
        assert_eq!(nav.len(), 6);
        for row in orin_models {
            let sha = row[2].as_str().unwrap();
            let pick = openpilot_jetlink::jetson_pick::navigation_pick(sha).unwrap();
            assert_eq!(nav.contains(&row[2]), pick.is_some(), "{sha}");
        }
        assert_eq!(
            &orin_models[openpilot_ssikssik::MODELS.len()..],
            [
                serde_json::json!([first_sha, "Winter Drive", first_sha]),
                serde_json::json!([extra_sha, "Autumn Drive", extra_sha]),
            ]
            .as_slice()
        );

        // POST /api/egpu/model/library (action="orin") accepts the cached addition SHA.
        let pick_extra = serde_json::json!({"action": "orin", "model": extra_sha}).to_string();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_extra.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert_eq!(reply["library"]["orin_next_model"], extra_sha);
        let next_slot: serde_json::Value =
            serde_json::from_slice(&params.get(openpilot_ssikssik::NEXT).unwrap().unwrap())
                .unwrap();
        assert_eq!(next_slot["sha256"], extra_sha);
        assert_eq!(next_slot["boot"], "boot-test");
        assert!(!request_path.exists());

        // Once active in SsikssikJetlinkModel, status reports it as orin_model and re-selection wakes park.
        params
            .put(
                openpilot_ssikssik::ACTIVE,
                serde_json::json!({"sha256": extra_sha, "displayName": "Autumn Drive"})
                    .to_string()
                    .as_bytes(),
            )
            .unwrap();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_extra.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["library"]["orin_model"], extra_sha);
        assert_eq!(reply["library"]["orin_next_model"], serde_json::Value::Null);
        assert!(request_path.exists());

        // Corrupted cache file is ignored gracefully and unlisted SHAs are rejected.
        std::fs::write(library.storage.join(jetlink_catalog::FILE_NAME), b"{broken").unwrap();
        let fallback_status = status_with_parked(&library, &repo, Some(&params), false);
        assert_eq!(
            fallback_status["orin_models"].as_array().unwrap().len(),
            openpilot_ssikssik::MODELS.len()
        );
        assert_eq!(
            fallback_status["orin_model"],
            openpilot_ssikssik::catalog::FAIRY_SHA
        );
        let unlisted = "44".repeat(32);
        for sha in [&extra_sha, &unlisted] {
            let pick = serde_json::json!({"action": "orin", "model": sha}).to_string();
            assert!(handle_action_with(
                &library,
                &repo,
                Ok(&params),
                pick.as_bytes(),
                true,
                &request_path,
            )
            .is_err());
        }
    }

    #[test]
    fn unknown_or_malformed_active_orin_model_falls_back_to_fairy() {
        let (dir, library, repo) = test_library();
        let params = openpilot_params::Params::open(&dir.path().join("params"), "d").unwrap();
        let request_path = dir.path().join("ssikssik-jetlink-request");
        params.put_bool("IsOffroad", true).unwrap();
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();

        let fairy = openpilot_ssikssik::catalog::FAIRY_SHA;
        let stale_sha = "55".repeat(32);
        let other = openpilot_ssikssik::model("n16-kr-v8").unwrap();

        // Missing slot falls back to FAIRY.
        assert_eq!(selected_sha_with_additions(&params, &[]).unwrap(), fairy);

        // Malformed JSON, non-object JSON, missing/non-string sha256, alias, and unknown/stale SHA
        // all fall back to FAIRY matching openpilot/jetlink_models.py:selected_sha().
        let invalid_payloads = [
            b"{broken".to_vec(),
            b"null".to_vec(),
            b"[]".to_vec(),
            b"{}".to_vec(),
            br#"{"sha256":123}"#.to_vec(),
            br#"{"sha256":"default"}"#.to_vec(),
            serde_json::json!({"sha256": stale_sha, "displayName": "Removed Model"})
                .to_string()
                .into_bytes(),
        ];
        for payload in invalid_payloads {
            params.put(openpilot_ssikssik::ACTIVE, &payload).unwrap();
            assert_eq!(selected_sha_with_additions(&params, &[]).unwrap(), fairy);

            let status = status_with_parked(&library, &repo, Some(&params), false);
            assert_eq!(status["orin_model"], fairy);
        }

        // With stale ACTIVE and NEXT == FAIRY, orin_next_model is suppressed as already active;
        // with NEXT == other valid model, orin_next_model reports other.
        params
            .put(
                openpilot_ssikssik::NEXT,
                serde_json::json!({"sha256": fairy, "boot": "boot-test"})
                    .to_string()
                    .as_bytes(),
            )
            .unwrap();
        let status = status_with_parked(&library, &repo, Some(&params), false);
        assert_eq!(status["orin_model"], fairy);
        assert_eq!(status["orin_next_model"], serde_json::Value::Null);

        params
            .put(
                openpilot_ssikssik::NEXT,
                serde_json::json!({"sha256": other.0, "boot": "boot-test"})
                    .to_string()
                    .as_bytes(),
            )
            .unwrap();
        let status = status_with_parked(&library, &repo, Some(&params), false);
        assert_eq!(status["orin_model"], fairy);
        assert_eq!(status["orin_next_model"], other.0);

        // Re-selecting FAIRY while parked when ACTIVE is stale still wakes the parked worker.
        let pick_fairy = serde_json::json!({"action": "orin", "model": fairy}).to_string();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_fairy.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert_eq!(reply["library"]["orin_model"], fairy);
        assert_eq!(reply["library"]["orin_next_model"], serde_json::Value::Null);
        assert!(request_path.exists());
    }

    #[test]
    fn orin_library_normalizes_parallax_entry_next_model_and_park_wakeup() {
        use openpilot_ssikssik::catalog::{PARALLAX_NAME, PARALLAX_SHA, SPRINGBOCK_SHA};
        let (dir, library, repo) = test_library();
        let params = openpilot_params::Params::open(&dir.path().join("params"), "d").unwrap();
        let request_path = dir.path().join("ssikssik-jetlink-request");
        params.put_bool("IsOnroad", true).unwrap();
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();
        params
            .put(
                openpilot_ssikssik::ACTIVE,
                serde_json::json!({"sha256": SPRINGBOCK_SHA, "displayName": "Springbok"})
                    .to_string()
                    .as_bytes(),
            )
            .unwrap();

        // Mode 0: Parallax is hidden from orin_models and orin_next_model is null.
        params.put("SsikssikCruiseMode", b"0").unwrap();
        let status = status_with_parked(&library, &repo, Some(&params), false);
        assert_eq!(status["orin_model"], SPRINGBOCK_SHA);
        assert_eq!(status["orin_next_model"], serde_json::Value::Null);
        assert_eq!(
            status["orin_models"].as_array().unwrap().len(),
            openpilot_ssikssik::MODELS.len()
        );

        // Mode 1 while on Springbok: orin_next_model shows PARALLAX_SHA and inserts Parallax right after Springbok.
        params.put("SsikssikCruiseMode", b"1").unwrap();
        let status = status_with_parked(&library, &repo, Some(&params), false);
        assert_eq!(status["orin_model"], SPRINGBOCK_SHA);
        assert_eq!(status["orin_next_model"], PARALLAX_SHA);
        let models = status["orin_models"].as_array().unwrap();
        let sb_idx = models.iter().position(|row| row[0] == SPRINGBOCK_SHA).unwrap();
        assert_eq!(
            models[sb_idx + 1],
            serde_json::json!([PARALLAX_SHA, PARALLAX_NAME, PARALLAX_SHA])
        );

        // Once active on PARALLAX_SHA with mode 1, re-selecting SPRINGBOCK_SHA while parked wakes park.
        params
            .put(
                openpilot_ssikssik::ACTIVE,
                serde_json::json!({"sha256": PARALLAX_SHA, "displayName": PARALLAX_NAME})
                    .to_string()
                    .as_bytes(),
            )
            .unwrap();
        let pick_sb = serde_json::json!({"action": "orin", "model": SPRINGBOCK_SHA}).to_string();
        let reply = handle_action_with(
            &library,
            &repo,
            Ok(&params),
            pick_sb.as_bytes(),
            true,
            &request_path,
        )
        .unwrap();
        assert_eq!(reply["ok"], true);
        assert_eq!(reply["library"]["orin_model"], PARALLAX_SHA);
        assert_eq!(reply["library"]["orin_next_model"], serde_json::Value::Null);
        assert!(request_path.exists());

        // Switching mode back to 0 while active on Parallax shows SPRINGBOCK_SHA as orin_next_model.
        params.put("SsikssikCruiseMode", b"0").unwrap();
        let status = status_with_parked(&library, &repo, Some(&params), false);
        assert_eq!(status["orin_model"], PARALLAX_SHA);
        assert_eq!(status["orin_next_model"], SPRINGBOCK_SHA);
    }
}
