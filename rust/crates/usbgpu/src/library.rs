//! Reviewed external models and a selection frozen for the whole device
//! boot, plus offroad cache maintenance. Port of carrot's
//! `common/big_model_catalog.py` and `selfdrive/modeld/model_library.py`.
//!
//! The setting is separate from downloaded/loaded model status: saving a
//! choice never changes a running model, including during worker recovery.
use serde_json::{json, Map, Value};
use std::{
    collections::{BTreeMap, BTreeSet, HashSet},
    fs, io,
    path::{Path, PathBuf},
    sync::Mutex,
    time::Instant,
};

pub const DEFAULT: &str = "n16";
/// Used only when the runtime package names no default internal model.
pub const INTERNAL_DEFAULT: &str = "scarab";
pub const INTERNAL_MODELS: [(&str, &str); 5] = [
    ("cd210", "CD210"),
    ("cheddar", "Cheddar"),
    ("scarab", "Scarab (1.0)"),
    ("dtr6", "DTR6"),
    ("k-model", "K-model Nav"),
];
/// Package directory and readiness marker of each internal model, as checked
/// by the manager before it freezes the boot choice.
const INTERNAL_PACKAGES: [(&str, &str, &str); 5] = [
    ("cd210", "driving-models", "current.json"),
    ("cheddar", "driving-models-cheddar", "current.json"),
    ("scarab", "driving-models-scarab", "graph.json"),
    ("dtr6", "driving-models-dtr6", "current.json"),
    ("k-model", "driving-models-k-model", "current.json"),
];

fn internal_name(key: &str) -> Option<&'static str> {
    INTERNAL_MODELS
        .iter()
        .find_map(|(id, name)| (*id == key).then_some(*name))
}

/// Same mapping as `openpilot_ssikssik::internal_model_id`: Scarab was saved as
/// "springbock" before it was told apart from the eGPU Springbok model.
fn canonical_internal(saved: &str) -> &str {
    match saved {
        "springbock" => "scarab",
        other => other,
    }
}

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Io(#[from] io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error("{0}")]
    Invalid(&'static str),
}

/// Catalog and model cache locations.
#[derive(Clone, Debug)]
pub struct Library {
    pub directory: PathBuf,
    pub storage: PathBuf,
    pub boot_id_path: PathBuf,
    /// Runtime package (`rust/bin`): internal model catalogs and the default
    /// internal model profile (`ssikssik-internal-model.json`).
    pub binaries: PathBuf,
}

fn read_json(path: &Path) -> Map<String, Value> {
    fs::read(path)
        .ok()
        .and_then(|b| serde_json::from_slice::<Value>(&b).ok())
        .and_then(|v| v.as_object().cloned())
        .unwrap_or_default()
}

fn atomic_json(path: &Path, value: &Value) -> Result<(), Error> {
    let parent = path.parent().ok_or(Error::Invalid("no parent"))?;
    fs::create_dir_all(parent)?;
    let temporary = parent.join(format!(
        ".selection-{}-{}",
        std::process::id(),
        path.file_name().and_then(|n| n.to_str()).unwrap_or("json")
    ));
    {
        use io::Write;
        let mut file = fs::File::create(&temporary)?;
        file.write_all(serde_json::to_string_pretty(value)?.as_bytes())?;
        file.write_all(b"\n")?;
        file.sync_all()?;
    }
    fs::rename(&temporary, path).map_err(|e| {
        let _ = fs::remove_file(&temporary);
        e.into()
    })
}

/// `library_lock`: one process-wide mutex and an exclusive file lock.
static LOCK: Mutex<()> = Mutex::new(());

static SIZES: Mutex<BTreeMap<String, (Instant, u64)>> = Mutex::new(BTreeMap::new());

impl Library {
    /// The device's catalog in `repository`, and the cache root.
    pub fn for_runtime(repository: &Path) -> Self {
        let storage = std::env::var_os("CARROT_BIG_MODEL_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                if Path::new("/TICI").is_file() {
                    PathBuf::from("/data/media/0/carrot/models")
                } else {
                    std::env::var_os("HOME")
                        .map(PathBuf::from)
                        .unwrap_or_default()
                        .join(".comma/models")
                }
            });
        Self {
            directory: repository.join("openpilot/selfdrive/modeld/model_catalog"),
            storage,
            boot_id_path: PathBuf::from("/proc/sys/kernel/random/boot_id"),
            binaries: repository.join("rust/bin"),
        }
    }

    fn locked<T>(&self, f: impl FnOnce() -> Result<T, Error>) -> Result<T, Error> {
        let _guard = LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        fs::create_dir_all(&self.storage)?;
        let file = fs::OpenOptions::new()
            .append(true)
            .create(true)
            .open(self.storage.join(".library.lock"))?;
        rustix::fs::flock(&file, rustix::fs::FlockOperation::LockExclusive)
            .map_err(io::Error::from)?;
        f()
    }

    pub fn catalog(&self) -> Result<Map<String, Value>, Error> {
        let value: Value = serde_json::from_slice(&fs::read(self.directory.join("catalog.json"))?)?;
        let mut entries = value
            .as_object()
            .cloned()
            .ok_or(Error::Invalid("catalog must be an object"))?;
        // These PKLs have native Chestnut bindings only. The retired md-v3
        // JetLink alias and its historical selection must stay retired.
        use crate::model_delivery as delivery;
        for (key, name, url, manifest) in [
            (
                "cinque-v3",
                "Cinque Terre V3",
                delivery::LEGACY_MANIFEST_URL,
                delivery::legacy_manifest(),
            ),
            (
                "mdm-retrained",
                "Mountain Dew (retrained)",
                delivery::RETRAINED_MANIFEST_URL,
                delivery::retrained_manifest(),
            ),
            (
                "md-v3-egpu",
                "Mountain Dew V3 (eGPU)",
                delivery::DEFAULT_MANIFEST_URL,
                delivery::pinned_manifest(),
            ),
        ] {
            let expected = json!({"name":name,"manifest_url":url,"egpu":manifest,"egpu_only":true});
            // The shared Python catalog now ships these three entries too.
            // Accept only the exact pinned descriptor, including the download origin.
            if let Some(existing) = entries.get(key) {
                if existing != &expected {
                    return Err(Error::Invalid("conflicting Chestnut catalog key"));
                }
            } else {
                entries.insert(key.into(), expected);
            }
        }
        for pin in crate::spt::pins() {
            let model = pin.manifest();
            if entries.insert(model.model_id.clone(),json!({"name":format!("{} (SPT)",pin.name),"manifest_url":pin.url,"egpu":model,"egpu_only":true})).is_some(){
                return Err(Error::Invalid("duplicate SPT model"));
            }
        }
        Ok(entries)
    }

    /// Curator-owned choices; retired metadata stays for safe cache cleanup.
    pub fn available(&self) -> Result<Map<String, Value>, Error> {
        let models: Map<String, Value> = self
            .catalog()?
            .into_iter()
            .filter(|(_, e)| e.get("retired") != Some(&Value::Bool(true)))
            .collect();
        if !models.contains_key(DEFAULT) {
            return Err(Error::Invalid(
                "catalog must retain an available default model",
            ));
        }
        Ok(models)
    }

    pub fn boot_id(&self) -> String {
        fs::read_to_string(&self.boot_id_path)
            .map(|s| s.trim().to_owned())
            .unwrap_or_else(|_| "desktop".into())
    }

    pub fn preferred(&self) -> Result<String, Error> {
        let value = read_json(&self.storage.join("selection.json"));
        let models = self.available()?;
        Ok(match value.get("selected").and_then(Value::as_str) {
            Some(key) if models.contains_key(key) => key.to_owned(),
            _ => DEFAULT.into(),
        })
    }

    /// Missing or corrupt boot state keeps the branch's known default.
    pub fn effective_id(&self) -> Result<String, Error> {
        let value = read_json(&self.storage.join("boot-selection.json"));
        let catalog = self.catalog()?;
        Ok(
            match (
                value.get("boot").and_then(Value::as_str),
                value.get("selected").and_then(Value::as_str),
            ) {
                (Some(boot), Some(key)) if boot == self.boot_id() && catalog.contains_key(key) => {
                    key.to_owned()
                }
                _ => DEFAULT.into(),
            },
        )
    }

    /// Sample `SsikssikCruiseMode` only on device (`/TICI`), matching `big_model_catalog.py`.
    pub fn parallax_requested(&self) -> bool {
        if !Path::new("/TICI").is_file() {
            return false;
        }
        let Ok(params) = openpilot_params::Params::for_runtime() else {
            return false;
        };
        let Ok(Some(bytes)) = params.get("SsikssikCruiseMode") else {
            return false;
        };
        std::str::from_utf8(bytes.trim_ascii())
            .ok()
            .and_then(|s| s.parse::<i32>().ok())
            .is_some_and(|mode| matches!(mode, 1..=3))
    }

    /// Match a committed signed Parallax release pin in `model_catalog/`.
    pub fn signed_parallax(&self) -> Option<Value> {
        self.signed_policy(false)
    }

    fn signed_policy(&self, noo: bool) -> Option<Value> {
        let file = if noo {
            "noo-release.json"
        } else {
            "parallax-release.json"
        };
        let release = read_json(&self.directory.join(file));
        if noo
            && release
                != serde_json::from_slice::<serde_json::Map<String, Value>>(include_bytes!(
                    "../../../../openpilot/selfdrive/modeld/model_catalog/noo-release.json"
                ))
                .ok()?
        {
            return None;
        }
        let spec = read_json(&self.directory.join("parallax.json"));
        let sig = release.get("signature").and_then(Value::as_str)?;
        if sig.is_empty() || release.contains_key("delivery") {
            return None;
        }
        let model = release.get("model")?.as_object()?;
        let sha = spec
            .get("sha256")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())?;
        let nbytes = spec
            .get("nbytes")
            .and_then(Value::as_u64)
            .filter(|&n| n > 0)?;
        if model.get("sha256").and_then(Value::as_str) == Some(sha)
            && model.get("size").and_then(Value::as_u64) == Some(nbytes)
        {
            Some(Value::Object(release))
        } else {
            None
        }
    }

    /// Return the validated Parallax profile frozen into `boot-selection.json` for this boot.
    pub fn parallax_profile(&self) -> Option<Value> {
        let boot = read_json(&self.storage.join("boot-selection.json"));
        if boot.get("boot").and_then(Value::as_str) != Some(self.boot_id().as_str())
            || !matches!(
                boot.get("selected").and_then(Value::as_str),
                Some("springbock" | "springbock-noo-v8")
            )
        {
            return None;
        }
        let profile = boot.get("parallax")?;
        if boot["selected"] == "springbock-noo-v8" {
            return self.signed_policy(true).filter(|pin| pin == profile);
        }
        if !profile.as_object().is_some_and(|obj| !obj.is_empty()) {
            return None;
        }
        let expected_local = read_json(&self.directory.join("parallax-local.json"));
        if (!expected_local.is_empty() && profile == &Value::Object(expected_local))
            || self.signed_parallax().as_ref() == Some(profile)
        {
            Some(profile.clone())
        } else {
            None
        }
    }

    /// Accept the pending preference once per real boot, before any backend.
    pub fn freeze_boot(&self) -> Result<String, Error> {
        self.freeze_boot_with_parallax(self.parallax_requested())
    }

    fn freeze_boot_with_parallax(&self, parallax_on: bool) -> Result<String, Error> {
        self.locked(|| {
            let path = self.storage.join("boot-selection.json");
            let value = read_json(&path);
            let catalog = self.catalog()?;
            if let (Some(boot), Some(key)) = (
                value.get("boot").and_then(Value::as_str),
                value.get("selected").and_then(Value::as_str),
            ) {
                if boot == self.boot_id() && catalog.contains_key(key) {
                    return Ok(key.to_owned());
                }
            }
            let selected = self.preferred()?;
            let mut record = json!({"boot": self.boot_id(), "selected": selected});
            if catalog[&selected]["egpu_only"] == true {
                let previous = value
                    .get("jetson")
                    .or_else(|| value.get("selected"))
                    .and_then(Value::as_str)
                    .filter(|key| {
                        catalog.get(*key).is_some_and(|entry| {
                            entry["retired"] != true && entry["egpu_only"] != true
                        })
                    })
                    .unwrap_or(DEFAULT);
                // A signed NOO policy is valid only while that exact boot
                // choice is active. Keep the ordinary graph for eGPU boots.
                record["jetson"] = json!(if previous == "springbock-noo-v8" {
                    "springbock"
                } else {
                    previous
                });
            }
            if selected == "springbock-noo-v8" {
                record["parallax"] = self
                    .signed_policy(true)
                    .ok_or(Error::Invalid("NOO v8 release pin"))?;
            } else if selected == "springbock" {
                let local = read_json(&self.storage.join("parallax-jetson.json"));
                let expected_local = read_json(&self.directory.join("parallax-local.json"));
                if !local.is_empty() && local == expected_local {
                    record["parallax"] = Value::Object(local);
                } else if local.is_empty() && parallax_on {
                    if let Some(release) = self.signed_parallax() {
                        record["parallax"] = release;
                    }
                }
            }
            atomic_json(&path, &record)?;
            Ok(selected)
        })
    }

    pub fn selected(&self) -> Result<Value, Error> {
        let key = self.effective_id()?;
        self.catalog()?
            .remove(&key)
            .ok_or(Error::Invalid("unknown model"))
    }

    pub fn select(&self, key: &str) -> Result<(), Error> {
        self.locked(|| {
            if !self.available()?.contains_key(key) {
                return Err(Error::Invalid("model is not available"));
            }
            let mut value = read_json(&self.storage.join("selection.json"));
            value.insert("selected".into(), Value::String(key.into()));
            atomic_json(&self.storage.join("selection.json"), &Value::Object(value))
        })
    }

    /// Pending internal driving model (`internal-selection.json`), independent
    /// of external eGPU/Jetson model selection.
    pub fn internal_selected(&self) -> String {
        let value = read_json(&self.storage.join("internal-selection.json"));
        match value
            .get("selected")
            .and_then(Value::as_str)
            .map(canonical_internal)
        {
            Some(key) if internal_name(key).is_some() => key.to_owned(),
            _ => self.internal_default(),
        }
    }

    /// The model the manager uses when nothing was chosen: the runtime
    /// package's `ssikssik-internal-model.json`.
    pub fn internal_default(&self) -> String {
        let value = read_json(&self.binaries.join("ssikssik-internal-model.json"));
        match value
            .get("selected")
            .and_then(Value::as_str)
            .map(canonical_internal)
        {
            Some(key) if internal_name(key).is_some() => key.to_owned(),
            _ => INTERNAL_DEFAULT.into(),
        }
    }

    /// Whether the runtime package carries this internal model. The manager
    /// refuses to start with a choice that is not packaged.
    pub fn internal_packaged(&self, key: &str) -> bool {
        let key = canonical_internal(key);
        INTERNAL_PACKAGES
            .iter()
            .find(|(id, _, _)| *id == key)
            .is_some_and(|(_, directory, marker)| {
                self.binaries.join(directory).join(marker).is_file()
            })
    }

    /// Frozen boot internal driving model (`internal-boot-selection.json`).
    pub fn internal_effective_id(&self) -> String {
        let value = read_json(&self.storage.join("internal-boot-selection.json"));
        match (
            value.get("boot").and_then(Value::as_str),
            value.get("selected").and_then(Value::as_str),
        ) {
            (Some(boot), Some(key))
                if boot == self.boot_id() && internal_name(canonical_internal(key)).is_some() =>
            {
                canonical_internal(key).to_owned()
            }
            _ => self.internal_default(),
        }
    }

    pub fn select_internal(&self, key: &str) -> Result<(), Error> {
        let key = canonical_internal(key);
        self.locked(|| {
            if internal_name(key).is_none() {
                return Err(Error::Invalid("unknown internal model"));
            }
            if !self.internal_packaged(key) {
                return Err(Error::Invalid("internal model is not in this package"));
            }
            atomic_json(
                &self.storage.join("internal-selection.json"),
                &json!({"selected": key}),
            )
        })
    }

    /// `internal_model_catalog.status()`.
    pub fn internal_status(&self) -> Value {
        let current = self.internal_effective_id();
        let pending = self.internal_selected();
        let frozen = read_json(&self.storage.join("internal-boot-selection.json"));
        let failed = frozen.get("failed").and_then(Value::as_bool) == Some(true)
            && frozen.get("boot").and_then(Value::as_str) == Some(self.boot_id().as_str());
        // The manager applies a packaged choice in Park or when the car is off.
        // One that already failed to load waits for the next boot.
        let refused = failed
            && frozen
                .get("failed_model")
                .and_then(Value::as_str)
                .map(canonical_internal)
                == Some(pending.as_str());
        let change = if current == pending {
            ""
        } else if refused || !self.internal_packaged(&pending) {
            "reboot"
        } else {
            "ready"
        };
        let models: Vec<Value> = INTERNAL_MODELS
            .iter()
            .map(|(id, name)| {
                json!({"id": id, "name": name, "available": self.internal_packaged(id)})
            })
            .collect();
        json!({
            "models": models,
            "effective": current,
            "selected": pending,
            "change": change,
            "reboot_required": change == "reboot",
            "failed": failed,
        })
    }

    pub fn model_spec(&self, key: &str) -> Result<Value, Error> {
        let catalog = self.catalog()?;
        let spec = catalog
            .get(key)
            .and_then(|e| e.get("jetson_spec"))
            .and_then(Value::as_str)
            .ok_or(Error::Invalid("unknown model"))?;
        Ok(serde_json::from_slice(&fs::read(
            self.directory.join(spec),
        )?)?)
    }

    /// The ONNX a Jetlink host runs for `key`: `big_driving_supercombo.onnx`
    /// beside the eGPU export of the model whose spec it shares (Flip Flop
    /// runs MD v3's graph on a host).
    pub fn onnx_url(&self, key: &str) -> Result<String, Error> {
        let catalog = self.catalog()?;
        let entry = catalog.get(key).ok_or(Error::Invalid("unknown model"))?;
        let spec = entry["jetson_spec"]
            .as_str()
            .ok_or(Error::Invalid("unknown model"))?;
        if key == "springbock-noo-v8" {
            let pin = self
                .signed_policy(true)
                .ok_or(Error::Invalid("NOO v8 release pin"))?;
            return pin["model"]["url"]
                .as_str()
                .filter(|s| s.starts_with("https://"))
                .map(str::to_owned)
                .ok_or(Error::Invalid("NOO v8 model url"));
        }
        let owner = catalog.get(spec.trim_end_matches(".json")).unwrap_or(entry);
        let url = owner["egpu"]["url"]
            .as_str()
            .filter(|url| url.starts_with("https://"))
            .ok_or(Error::Invalid("model url"))?;
        let base = url.rsplit_once('/').ok_or(Error::Invalid("model url"))?.0;
        Ok(format!("{base}/big_driving_supercombo.onnx"))
    }

    pub fn egpu_only(&self, key: &str) -> Result<bool, Error> {
        Ok(self
            .catalog()?
            .get(key)
            .ok_or(Error::Invalid("unknown model"))?["egpu_only"]
            == true)
    }

    /// Navigation inputs in the eGPU graph itself. NOO v8 uses the regular
    /// Springbok PKL on eGPU and adds map engines on the signed v2 host only.
    pub fn noo(&self, key: &str) -> Result<bool, Error> {
        if self.egpu_only(key)? {
            return Ok(false);
        }
        let inputs = &self.model_spec(key)?["input_shapes"];
        Ok(inputs["nav_map"] == json!([1, 1, 256, 256]) && inputs["navigation"] == json!([1, 47]))
    }

    fn protected_ids(&self) -> Result<BTreeSet<String>, Error> {
        let mut protected = BTreeSet::from([self.effective_id()?, self.preferred()?]);
        let state = read_json(&self.storage.join("state.json"));
        let active = state
            .get("active")
            .and_then(|a| a.get("sha256"))
            .and_then(Value::as_str);
        for (key, entry) in self.catalog()? {
            if active.is_some() && entry["egpu"]["sha256"].as_str() == active {
                protected.insert(key);
            }
        }
        // Both Jetson policies share the eGPU PKL and cache paths.
        if protected.contains("springbock") || protected.contains("springbock-noo-v8") {
            protected.extend(["springbock".to_owned(), "springbock-noo-v8".to_owned()]);
        }
        Ok(protected)
    }

    fn paths(&self, key: &str) -> Result<[PathBuf; 3], Error> {
        let catalog = self.catalog()?;
        let item = &catalog.get(key).ok_or(Error::Invalid("unknown model"))?["egpu"];
        let filename = item["filename"]
            .as_str()
            .ok_or(Error::Invalid("filename"))?;
        let sha = item["sha256"].as_str().ok_or(Error::Invalid("sha256"))?;
        let path = Path::new(filename);
        let stem = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or_default();
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .map(|e| format!(".{e}"))
            .unwrap_or_default();
        let model = self
            .storage
            .join(format!("{stem}-{}{ext}", &sha[..16.min(sha.len())]));
        let part = PathBuf::from(format!("{}.part", model.display()));
        Ok([model, part, self.storage.join("precompiled").join(sha)])
    }

    fn unique_bytes(items: &[PathBuf]) -> u64 {
        use std::os::unix::fs::MetadataExt;
        let mut seen = HashSet::new();
        let mut total = 0;
        let mut visit = |path: &Path| {
            if let Ok(meta) = fs::symlink_metadata(path) {
                if meta.is_file() && seen.insert((meta.dev(), meta.ino())) {
                    total += meta.len();
                }
            }
        };
        for item in items {
            let meta = fs::symlink_metadata(item);
            if meta.as_ref().is_ok_and(fs::Metadata::is_dir) {
                let mut stack = vec![item.clone()];
                while let Some(dir) = stack.pop() {
                    for entry in fs::read_dir(&dir).into_iter().flatten().flatten() {
                        let path = entry.path();
                        match fs::symlink_metadata(&path) {
                            Ok(m) if m.is_dir() => stack.push(path),
                            Ok(_) => visit(&path),
                            Err(_) => {}
                        }
                    }
                }
            } else {
                visit(item);
            }
        }
        total
    }

    fn cached_bytes(&self, key: &str) -> Result<u64, Error> {
        let mut sizes = SIZES
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some((stamp, size)) = sizes.get(key) {
            if stamp.elapsed().as_secs_f64() <= 30. {
                return Ok(*size);
            }
        }
        let size = Self::unique_bytes(&self.paths(key)?);
        sizes.insert(key.to_owned(), (Instant::now(), size));
        Ok(size)
    }

    fn remove_cache(&self, key: &str, offroad: &dyn Fn() -> bool) -> Result<(), Error> {
        self.locked(|| {
            if !self.catalog()?.contains_key(key) {
                return Err(Error::Invalid("unknown model"));
            }
            // Same lock as launch/background delivery: never remove a file being installed.
            let lock = fs::OpenOptions::new()
                .append(true)
                .create(true)
                .open("/tmp/big_model_update.lock")?;
            rustix::fs::flock(&lock, rustix::fs::FlockOperation::NonBlockingLockExclusive)
                .map_err(io::Error::from)?;
            if !offroad() {
                return Err(Error::Invalid("offroad state changed"));
            }
            if self.protected_ids()?.contains(key) {
                return Err(Error::Invalid(
                    "running, installed active or selected model is protected",
                ));
            }
            let root = fs::canonicalize(&self.storage)?;
            let paths = self.paths(key)?;
            for path in &paths {
                let resolved = fs::canonicalize(path).unwrap_or_else(|_| path.clone());
                if !resolved.starts_with(&root)
                    || fs::symlink_metadata(path).is_ok_and(|m| m.file_type().is_symlink())
                {
                    return Err(Error::Invalid("model cache path escapes storage"));
                }
            }
            for path in &paths {
                if path.is_dir() {
                    fs::remove_dir_all(path)?;
                } else if path.exists() {
                    fs::remove_file(path)?;
                }
            }
            SIZES
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .remove(key);
            if self.egpu_only(key)? {
                return Ok(());
            }
            let queue_path = self.storage.join("jetson-delete.json");
            let mut keys: BTreeSet<String> = read_json(&queue_path)
                .get("models")
                .and_then(Value::as_array)
                .map(|a| {
                    a.iter()
                        .filter_map(|v| v.as_str().map(str::to_owned))
                        .collect()
                })
                .unwrap_or_default();
            keys.insert(key.to_owned());
            atomic_json(&queue_path, &json!({"models": keys}))
        })
    }

    /// Apply reviewed catalog retirements only while actually offroad.
    pub fn reconcile_retired(&self, offroad: &dyn Fn() -> bool) -> Vec<String> {
        if !offroad() {
            return Vec::new();
        }
        let mut removed = Vec::new();
        let Ok(catalog) = self.catalog() else {
            return removed;
        };
        // Cache names are content-addressed. A retired alias can share
        // its PKL with a current eGPU-only entry.
        let live: BTreeSet<_> = catalog
            .values()
            .filter(|e| e["retired"] != true)
            .filter_map(|e| e["egpu"]["sha256"].as_str())
            .collect();
        for (key, entry) in &catalog {
            if entry["egpu"]["sha256"]
                .as_str()
                .is_some_and(|sha| live.contains(sha))
            {
                continue;
            }
            if entry.get("retired") != Some(&Value::Bool(true)) {
                continue;
            }
            if !offroad() {
                break;
            }
            // Running/selected/active or delivery busy: retry after transition.
            if self.remove_cache(key, offroad).is_ok() {
                removed.push(key.clone());
            }
        }
        removed
    }

    /// `model_library.status()`; `monotonic` is `time.monotonic()`.
    pub fn status(&self, monotonic: f64) -> Result<Value, Error> {
        let preferred = self.preferred()?;
        let effective = self.effective_id()?;
        let protected = self.protected_ids()?;
        let host = read_json(&self.storage.join("jetson-library.json"));
        let host_fresh = host.get("boot").and_then(Value::as_str) == Some(self.boot_id().as_str())
            && host
                .get("updated")
                .and_then(Value::as_f64)
                .is_some_and(|u| (0. ..30.).contains(&(monotonic - u)));
        let queue: Vec<String> = read_json(&self.storage.join("jetson-delete.json"))
            .get("models")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_str().map(str::to_owned))
                    .collect()
            })
            .unwrap_or_default();
        let mut rows = Vec::new();
        for (key, entry) in self.available()? {
            let only = entry["egpu_only"] == true;
            let sha = if only {
                Value::Null
            } else {
                self.model_spec(&key)?["sha256"].clone()
            };
            rows.push(json!({
                "id": key, "name": entry["name"], "noo": self.noo(&key)?,
                "signed_v2_noo": key == "springbock-noo-v8",
                "protected": protected.contains(&key), "egpu_bytes": self.cached_bytes(&key)?,
                "egpu_only":only, "download_bytes": entry["egpu"]["size"], "jetson_sha256": sha,
                "jetson_bytes": if host_fresh && !only { host.get("models").and_then(|m| m.get(sha.as_str().unwrap_or_default())).cloned().unwrap_or(Value::Null) } else { Value::Null },
                "delete_pending": queue.contains(&key),
            }));
        }
        let catalog = self.catalog()?;
        let internal_selection = self.internal_status();
        let internal_label = internal_selection["effective"]
            .as_str()
            .and_then(internal_name)
            .unwrap_or("CD210");
        let internal_reboot = internal_selection["reboot_required"]
            .as_bool()
            .unwrap_or(false);
        Ok(json!({
            "models": rows, "effective": effective, "selected": preferred,
            "reboot_required": effective != preferred || internal_reboot,
            "internal": internal_label,
            "internal_noo": ["k-model"],
            "internal_failed": internal_selection["failed"],
            "internal_selection": internal_selection,
            "effective_name": catalog[&effective]["name"], "effective_noo": self.noo(&effective)?,
            "jetson_inventory_fresh": host_fresh,
        }))
    }
}

impl Library {
    /// The frozen selection's manifest URL (`big_model.DEFAULT_MANIFEST_URL`).
    pub fn selected_manifest_url(&self) -> Option<String> {
        self.selected()
            .ok()?
            .get("manifest_url")?
            .as_str()
            .map(str::to_owned)
    }

    /// `fetch_manifest`: reviewed catalog pins resolve without network.
    pub fn catalog_manifest(&self, url: &str) -> Option<crate::model::Manifest> {
        self.catalog().ok()?.values().find_map(|entry| {
            (entry.get("manifest_url")?.as_str()? == url)
                .then(|| serde_json::from_value(entry.get("egpu")?.clone()).ok())
                .flatten()
        })
    }
}

/// The library of the repository this process runs from.
pub fn current() -> Library {
    Library::for_runtime(&std::env::current_dir().unwrap_or_default())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn library() -> Library {
        let root = std::env::temp_dir().join(format!(
            "library-{}-{:?}",
            std::process::id(),
            std::thread::current().id()
        ));
        let _ = fs::remove_dir_all(&root);
        let mut lib =
            Library::for_runtime(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../..")));
        lib.storage = root.join("models");
        lib.boot_id_path = root.join("boot_id");
        lib.binaries = root.join("bin");
        fs::create_dir_all(&root).unwrap();
        fs::write(&lib.boot_id_path, "boot-a\n").unwrap();
        for (_, directory, marker) in INTERNAL_PACKAGES {
            fs::create_dir_all(lib.binaries.join(directory)).unwrap();
            fs::write(lib.binaries.join(directory).join(marker), "{}").unwrap();
        }
        lib
    }

    #[test]
    fn shared_catalog_rejects_conflicting_chestnut_pin() {
        let mut lib = library();
        let mut entries = read_json(&lib.directory.join("catalog.json"));
        entries.get_mut("cinque-v3").unwrap()["egpu"]["size"] = json!(1);
        lib.directory = lib.storage.clone();
        atomic_json(&lib.directory.join("catalog.json"), &Value::Object(entries)).unwrap();
        assert!(matches!(
            lib.catalog(),
            Err(Error::Invalid("conflicting Chestnut catalog key"))
        ));
    }

    #[test]
    fn egpu_only_boot_preserves_last_jetson_choice_across_reboots() {
        let lib = library();
        lib.select("flip-flop").unwrap();
        lib.freeze_boot().unwrap();
        let spt = crate::spt::pins()[0].manifest().model_id;
        for id in ["cinque-v3", spt.as_str(), "md-v3-egpu"] {
            lib.select(id).unwrap();
            fs::write(&lib.boot_id_path, id).unwrap();
            assert_eq!(lib.freeze_boot().unwrap(), id);
            assert_eq!(
                read_json(&lib.storage.join("boot-selection.json"))["jetson"],
                "flip-flop"
            );
        }
    }

    #[test]
    fn egpu_only_boot_does_not_inherit_the_noo_policy() {
        let lib = library();
        lib.select("springbock-noo-v8").unwrap();
        lib.freeze_boot().unwrap();
        assert!(lib.parallax_profile().is_some());
        for id in ["cinque-v3", "md-v3-egpu"] {
            lib.select(id).unwrap();
            fs::write(&lib.boot_id_path, id).unwrap();
            assert_eq!(lib.freeze_boot().unwrap(), id);
            assert_eq!(
                read_json(&lib.storage.join("boot-selection.json"))["jetson"],
                "springbock"
            );
            assert!(lib.parallax_profile().is_none());
        }
    }

    #[test]
    fn chestnut_only_models_are_selectable_without_jetlink_or_retired_cache_cleanup() {
        let lib = library();
        let rows = lib.status(0.).unwrap();
        for key in ["cinque-v3", "mdm-retrained", "md-v3-egpu"] {
            let row = rows["models"]
                .as_array()
                .unwrap()
                .iter()
                .find(|r| r["id"] == key)
                .unwrap();
            assert_eq!(row["egpu_only"], true);
            assert!(row["jetson_sha256"].is_null());
            assert_eq!(row["noo"], false);
            assert!(lib.onnx_url(key).is_err());
            lib.select(key).unwrap();
            fs::write(&lib.boot_id_path, key).unwrap();
            assert_eq!(lib.freeze_boot().unwrap(), key);
            let manifest = lib
                .catalog_manifest(&lib.selected_manifest_url().unwrap())
                .unwrap();
            assert!(manifest.validate());
            assert_eq!(manifest.sha256, lib.selected().unwrap()["egpu"]["sha256"]);
        }
        lib.select(DEFAULT).unwrap();
        fs::write(&lib.boot_id_path, "next").unwrap();
        lib.freeze_boot().unwrap();
        let p = lib.paths("md-v3-egpu").unwrap();
        fs::write(&p[0], b"cached").unwrap();
        lib.reconcile_retired(&|| true);
        assert!(p[0].is_file());
        assert!(lib.select("md-v3").is_err());
    }

    #[test]
    fn spt_selection_roundtrips_without_jetlink() {
        let lib = library();
        let status = lib.status(0.).unwrap();
        for pin in crate::spt::pins() {
            let id = pin.manifest().model_id;
            let row = status["models"]
                .as_array()
                .unwrap()
                .iter()
                .find(|v| v["id"] == id)
                .unwrap();
            assert_eq!(row["egpu_only"], true);
            assert_eq!(row["noo"], false);
            assert!(row["jetson_sha256"].is_null());
            lib.select(&id).unwrap();
            fs::write(&lib.boot_id_path, &id).unwrap();
            assert_eq!(lib.freeze_boot().unwrap(), id);
            let url = lib.selected_manifest_url().unwrap();
            assert_eq!(lib.catalog_manifest(&url).unwrap().sha256, pin.sha256);
        }
    }

    #[test]
    fn selection_applies_on_the_next_boot_only() {
        let lib = library();
        assert_eq!(lib.effective_id().unwrap(), DEFAULT);
        assert_eq!(lib.freeze_boot().unwrap(), DEFAULT);
        lib.select("light-speed").unwrap();
        assert_eq!(lib.effective_id().unwrap(), DEFAULT, "frozen for this boot");
        assert_eq!(lib.freeze_boot().unwrap(), DEFAULT);
        fs::write(&lib.boot_id_path, "boot-b\n").unwrap();
        assert_eq!(lib.freeze_boot().unwrap(), "light-speed");
        assert!(
            lib.select("md-v3").is_err(),
            "retired models cannot be selected"
        );
        assert!(lib.noo(DEFAULT).is_ok());
        let status = lib.status(0.).unwrap();
        assert_eq!(status["effective"], "light-speed");
        assert_eq!(status["reboot_required"], false);
    }

    #[test]
    fn host_onnx_lives_beside_the_export_whose_graph_it_shares() {
        let lib = library();
        assert_eq!(
            lib.onnx_url("n16").unwrap(),
            "https://upload.shind0.synology.me/models/comma4-big-nav-n16-96244b1f/big_driving_supercombo.onnx"
        );
        assert_eq!(
            lib.onnx_url("flip-flop").unwrap(),
            "https://upload.shind0.synology.me/models/comma4-big-md-v3-1365126a/big_driving_supercombo.onnx"
        );
    }

    #[test]
    fn springbock_loads_from_catalog_with_expected_contract_and_non_noo() {
        let lib = library();
        let available = lib.available().unwrap();
        assert!(available.contains_key("springbock"));
        assert_eq!(available["springbock"]["name"], "Springbok");
        let spec = lib.model_spec("springbock").unwrap();
        assert_eq!(
            spec["sha256"],
            "833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432"
        );
        assert_eq!(spec["nbytes"], 766_137_036);
        assert_eq!(
            lib.onnx_url("springbock").unwrap(),
            "https://upload.shind0.synology.me/models/comma4-big-springbock-165e00a3/big_driving_supercombo.onnx"
        );
        assert!(!lib.noo("springbock").unwrap());

        lib.select("springbock").unwrap();
        assert_eq!(lib.preferred().unwrap(), "springbock");
        let status = lib.status(0.).unwrap();
        assert_eq!(status["reboot_required"], true);
        let row = status["models"]
            .as_array()
            .unwrap()
            .iter()
            .find(|m| m["id"] == "springbock")
            .expect("springbock row in status");
        assert_eq!(row["name"], "Springbok");
        assert_eq!(row["noo"], false);
        assert_eq!(
            row["jetson_sha256"],
            "833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432"
        );
    }

    #[test]
    fn internal_selection_tracks_pending_choice_without_live_switch() {
        let lib = library();
        let status = lib.status(0.).unwrap();
        assert_eq!(status["internal"], "Scarab (1.0)");
        assert_eq!(status["internal_selection"]["effective"], "scarab");
        assert_eq!(status["internal_selection"]["selected"], "scarab");
        assert_eq!(status["internal_selection"]["reboot_required"], false);
        assert_eq!(status["reboot_required"], false);

        lib.select_internal("dtr6").unwrap();
        assert_eq!(lib.internal_selected(), "dtr6");
        assert_eq!(lib.internal_effective_id(), "scarab");
        let status = lib.status(0.).unwrap();
        assert_eq!(status["internal"], "Scarab (1.0)");
        assert_eq!(status["internal_selection"]["selected"], "dtr6");
        assert_eq!(status["internal_selection"]["change"], "ready");
        assert_eq!(status["internal_selection"]["reboot_required"], false);
        assert_eq!(status["reboot_required"], false);

        for invalid in ["unknown", "../cd210", "", "popv2"] {
            assert!(lib.select_internal(invalid).is_err(), "{invalid}");
        }
        assert_eq!(lib.internal_selected(), "dtr6");

        fs::write(
            lib.storage.join("internal-boot-selection.json"),
            r#"{"boot":"boot-a","selected":"dtr6"}"#,
        )
        .unwrap();
        let status = lib.status(0.).unwrap();
        assert_eq!(status["internal"], "DTR6");
        assert_eq!(status["internal_selection"]["effective"], "dtr6");
        assert_eq!(status["internal_selection"]["reboot_required"], false);
        assert_eq!(status["reboot_required"], false);
    }

    #[test]
    fn internal_default_follows_the_package_and_unpackaged_models_are_refused() {
        let lib = library();
        // The package names CD210, as builds made before Scarab was packaged did.
        fs::write(
            lib.binaries.join("ssikssik-internal-model.json"),
            r#"{"selected":"cd210"}"#,
        )
        .unwrap();
        assert_eq!(lib.internal_default(), "cd210");
        let status = lib.internal_status();
        assert_eq!(status["effective"], "cd210");
        assert_eq!(status["selected"], "cd210");
        assert_eq!(status["reboot_required"], false);

        fs::remove_file(lib.binaries.join("driving-models-scarab/graph.json")).unwrap();
        assert!(!lib.internal_packaged("scarab"));
        assert!(lib.select_internal("scarab").is_err());
        assert!(!lib.storage.join("internal-selection.json").exists());
        let status = lib.internal_status();
        let row = |id: &str| {
            status["models"]
                .as_array()
                .unwrap()
                .iter()
                .find(|m| m["id"] == id)
                .unwrap()
                .clone()
        };
        assert_eq!(row("scarab")["available"], false);
        assert_eq!(row("cheddar")["available"], true);
        assert_eq!(row("k-model")["available"], true);
        lib.select_internal("k-model").unwrap();
        assert_eq!(lib.internal_selected(), "k-model");
        fs::remove_file(lib.binaries.join("driving-models-k-model/current.json")).unwrap();
        assert!(lib.select_internal("k-model").is_err());
        let frozen = lib.storage.join("internal-boot-selection.json");
        for model in ["k-model", "scarab", "cheddar", "dtr6"] {
            let mut value = serde_json::json!({"boot": lib.boot_id(), "selected": "cd210", "failed": true, "failed_model": model});
            fs::write(&frozen, value.to_string()).unwrap();
            let status = lib.internal_status();
            assert_eq!(status["failed"], true, "{model}");
            // The saved k-model is no longer in the package.
            assert_eq!(status["change"], "reboot", "{model}");
            assert_eq!(status["reboot_required"], true, "{model}");
            value["boot"] = "earlier".into();
            fs::write(&frozen, value.to_string()).unwrap();
            assert_eq!(lib.internal_status()["failed"], false, "{model}");
        }
    }

    #[test]
    fn legacy_springbock_internal_choice_reads_as_scarab() {
        let lib = library();
        fs::create_dir_all(&lib.storage).unwrap();
        fs::write(
            lib.storage.join("internal-selection.json"),
            r#"{"selected":"springbock"}"#,
        )
        .unwrap();
        fs::write(
            lib.storage.join("internal-boot-selection.json"),
            r#"{"boot":"boot-a","selected":"springbock"}"#,
        )
        .unwrap();
        assert_eq!(lib.internal_selected(), "scarab");
        assert_eq!(lib.internal_effective_id(), "scarab");
        assert!(lib.internal_packaged("springbock"));
        // A cached old web page may still send the old id; save the current one.
        lib.select_internal("springbock").unwrap();
        let saved = read_json(&lib.storage.join("internal-selection.json"));
        assert_eq!(saved["selected"], "scarab");
    }

    #[test]
    fn noo_boot_is_pinned_and_shares_the_base_cache() {
        let lib = library();
        lib.select("springbock-noo-v8").unwrap();
        assert_eq!(
            lib.freeze_boot_with_parallax(false).unwrap(),
            "springbock-noo-v8"
        );
        let pin = lib.signed_policy(true).unwrap();
        assert_eq!(lib.parallax_profile(), Some(pin.clone()));
        assert_ne!(lib.parallax_profile(), lib.signed_parallax());
        assert_eq!(
            lib.onnx_url("springbock-noo-v8").unwrap(),
            pin["model"]["url"].as_str().unwrap()
        );
        assert!(!lib.noo("springbock-noo-v8").unwrap());
        let status = lib.status(0.).unwrap();
        let row = status["models"]
            .as_array()
            .unwrap()
            .iter()
            .find(|m| m["id"] == "springbock-noo-v8")
            .unwrap();
        assert_eq!(row["noo"], false);
        assert_eq!(row["signed_v2_noo"], true);
        assert_eq!(status["effective_noo"], false);
        assert!(lib.protected_ids().unwrap().contains("springbock"));
        assert_eq!(
            lib.paths("springbock-noo-v8").unwrap(),
            lib.paths("springbock").unwrap()
        );
        lib.select("springbock").unwrap();
        assert_eq!(
            lib.freeze_boot_with_parallax(true).unwrap(),
            "springbock-noo-v8"
        );
        fs::write(&lib.boot_id_path, "next").unwrap();
        assert_eq!(lib.freeze_boot_with_parallax(true).unwrap(), "springbock");
        assert_eq!(lib.parallax_profile(), lib.signed_parallax());
        assert!(lib.protected_ids().unwrap().contains("springbock-noo-v8"));
    }

    #[test]
    fn parallax_boot_pin_supports_local_and_signed_release_for_springbock_only() {
        let lib = library();
        let signed = lib
            .signed_parallax()
            .expect("committed parallax-release.json must validate");
        assert_eq!(
            signed["model"]["sha256"],
            "74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9"
        );
        assert_eq!(signed["model"]["size"], 766_236_295);

        // Select springbock and freeze with parallax_on = false, no local override -> no profile.
        lib.select("springbock").unwrap();
        assert_eq!(lib.freeze_boot_with_parallax(false).unwrap(), "springbock");
        assert!(lib.parallax_profile().is_none());

        // Dropping parallax-jetson.json mid-boot does not change the frozen boot profile.
        let local = Value::Object(read_json(&lib.directory.join("parallax-local.json")));
        atomic_json(&lib.storage.join("parallax-jetson.json"), &local).unwrap();
        assert!(lib.parallax_profile().is_none());

        // On next boot, local parallax-jetson.json takes precedence.
        fs::write(&lib.boot_id_path, "boot-b\n").unwrap();
        assert_eq!(lib.freeze_boot_with_parallax(false).unwrap(), "springbock");
        assert_eq!(lib.parallax_profile(), Some(local));

        // Removing local override and enabling parallax_on freezes signed release on next boot.
        fs::remove_file(lib.storage.join("parallax-jetson.json")).unwrap();
        fs::write(&lib.boot_id_path, "boot-c\n").unwrap();
        assert_eq!(lib.freeze_boot_with_parallax(true).unwrap(), "springbock");
        assert_eq!(lib.parallax_profile(), Some(signed));

        // Selecting n16 ignores parallax even when parallax_on = true.
        lib.select("n16").unwrap();
        fs::write(&lib.boot_id_path, "boot-d\n").unwrap();
        assert_eq!(lib.freeze_boot_with_parallax(true).unwrap(), "n16");
        assert!(lib.parallax_profile().is_none());
    }
}
