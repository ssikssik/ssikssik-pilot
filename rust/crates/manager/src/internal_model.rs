//! A standalone runtime has no Python startup step to freeze model selection.
//! Only the staged profile supplies a first-boot choice. A stored choice wins.
//! While the car is off, or in Park on the internal model, `Switch` moves the
//! frozen choice to the saved one, so a new model does not need a reboot.
use crate::Error;
use serde_json::{json, Value};
use std::{
    fs::{self, File},
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
};

fn read(path: &Path) -> Result<Option<Value>, Error> {
    match fs::read(path) {
        Ok(bytes) => Ok(Some(serde_json::from_slice(&bytes)?)),
        Err(error) if error.kind() == ErrorKind::NotFound => Ok(None),
        Err(error) => Err(error.into()),
    }
}

const MODELS: [(&str, &str, &str); 5] = [
    ("cd210", "driving-models", "current.json"),
    ("cheddar", "driving-models-cheddar", "current.json"),
    ("scarab", "driving-models-scarab", "graph.json"),
    ("k-model", "driving-models-k-model", "current.json"),
    ("dtr6", "driving-models-dtr6", "current.json"),
];

fn known(id: &str) -> Option<&'static str> {
    let id = openpilot_ssikssik::internal_model_id(id);
    MODELS
        .iter()
        .map(|model| model.0)
        .find(|model| *model == id)
}

fn packaged(binaries: &Path, id: &str) -> bool {
    MODELS.iter().any(|(model, directory, marker)| {
        *model == id && binaries.join(directory).join(marker).is_file()
    })
}

fn persist(store: &Path, record: &Value) -> Result<(), Error> {
    let mut temp = tempfile::NamedTempFile::new_in(store)?;
    writeln!(temp, "{record}")?;
    temp.as_file().sync_all()?;
    temp.persist(store.join("internal-boot-selection.json"))
        .map_err(|error| error.error)?;
    Ok(())
}

/// Applies a saved choice within the same boot. The caller decides when that is
/// safe. A drivingd restart on its own never picks up a pending choice.
pub struct Switch {
    pub binaries: PathBuf,
    pub store: PathBuf,
    pub boot: String,
}

impl Switch {
    /// Record to write and whether the running model has to change.
    fn next(&self) -> Option<(Value, bool)> {
        let read = |name| read(&self.store.join(name)).ok().flatten();
        let want = known(read("internal-selection.json")?["selected"].as_str()?)?;
        let frozen = read("internal-boot-selection.json")?;
        if self.boot.is_empty() || frozen["boot"].as_str() != Some(&self.boot) {
            return None;
        }
        let changed = frozen["selected"].as_str().and_then(known) != Some(want);
        let failed = frozen["failed"] == true;
        // drivingd could not load this one. Only a reboot tries it again.
        let refused = failed && frozen["failed_model"].as_str().and_then(known) == Some(want);
        if refused || !(changed || failed) || !packaged(&self.binaries, want) {
            return None;
        }
        Some((json!({"boot": self.boot, "selected": want}), changed))
    }

    pub fn apply(&self) -> Result<bool, Error> {
        if self.next().is_none() {
            return Ok(false);
        }
        let lock = File::options()
            .create(true)
            .append(true)
            .open(self.store.join(".library.lock"))?;
        // Never wait in the manager loop. The next pass checks the car again.
        match lock.try_lock() {
            Ok(()) => {}
            Err(std::fs::TryLockError::WouldBlock) => return Ok(false),
            Err(std::fs::TryLockError::Error(error)) => return Err(error.into()),
        }
        // The web may have saved another choice, or drivingd a failure.
        let Some((record, changed)) = self.next() else {
            return Ok(false);
        };
        persist(&self.store, &record)?;
        Ok(changed)
    }
}

pub fn freeze(binaries: &Path, store: &Path, boot: &str) -> Result<(), Error> {
    freeze_checked(binaries, store, boot, |id| {
        // Use drivingd's own contract and asset checks without exposing a
        // tentative selection to any reader of the real boot file.
        let probe = tempfile::tempdir_in(store)?;
        fs::write(
            probe.path().join("internal-boot-selection.json"),
            serde_json::to_vec(&json!({"boot": boot, "selected": id}))?,
        )?;
        let status = std::process::Command::new(binaries.join("openpilot-driving-modeld"))
            .env_remove("MANAGER_DAEMON")
            .env("CARROT_BIG_MODEL_DIR", probe.path())
            .args(["--check", "--trusted-catalog"])
            .arg(binaries.join("driving-models"))
            .status()?;
        Ok(status.success())
    })
}

fn freeze_checked(
    binaries: &Path,
    store: &Path,
    boot: &str,
    verify: impl Fn(&str) -> Result<bool, Error>,
) -> Result<(), Error> {
    let Some(profile) = read(&binaries.join("ssikssik-internal-model.json"))? else {
        return Ok(());
    };
    if boot.is_empty() {
        return Err(Error::Contract("missing boot id"));
    }
    fs::create_dir_all(store)?;
    let lock = File::options()
        .create(true)
        .append(true)
        .open(store.join(".library.lock"))?;
    lock.lock()?;
    let path = store.join("internal-boot-selection.json");
    let frozen = read(&path)?;
    let current = frozen
        .as_ref()
        .filter(|value| value["boot"].as_str() == Some(boot));
    let pending = if current.is_none() {
        read(&store.join("internal-selection.json"))?
    } else {
        None
    };
    let choice = current.or(pending.as_ref()).unwrap_or(&profile);
    let selected = choice["selected"]
        .as_str()
        .and_then(known)
        .ok_or(Error::Contract("invalid internal model selection"))?;
    let packaged = packaged(binaries, selected);
    // Only the first selection may fall back here. Never replace a model after
    // the manager has frozen the choice, including on a mid-drive restart.
    // drivingd switches a packaged model that it cannot load to CD210 itself.
    let fallback = current.is_none()
        && selected != "cd210"
        && (!packaged || (selected == "k-model" && !verify(selected)?));
    if fallback {
        if !binaries.join("driving-models/current.json").is_file() || !verify("cd210")? {
            return Err(Error::Unavailable(format!(
                "internal models {selected} and cd210 are both unavailable"
            )));
        }
        eprintln!("internal model {selected} unavailable, using verified CD210 for this boot");
    } else if !packaged {
        return Err(Error::Unavailable(format!(
            "internal model {selected} is not packaged"
        )));
    }
    if current.is_none() {
        persist(
            store,
            &if fallback {
                json!({"boot":boot,"selected":"cd210","failed":true,"failed_model":selected})
            } else {
                json!({"boot":boot,"selected":selected})
            },
        )?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn k_missing_at_boot_falls_back_without_overwriting_the_preference() {
        let root = tempfile::tempdir().unwrap();
        let bin = root.path();
        let store = bin.join("store");
        fs::create_dir(&store).unwrap();
        let freeze =
            |bin: &Path, store: &Path, boot: &str| freeze_checked(bin, store, boot, |_| Ok(true));
        let pending = store.join("internal-selection.json");
        let boot = store.join("internal-boot-selection.json");
        fs::write(
            bin.join("ssikssik-internal-model.json"),
            r#"{"selected":"scarab"}"#,
        )
        .unwrap();
        fs::write(&pending, r#"{"selected":"k-model"}"#).unwrap();
        assert!(freeze(bin, &store, "a").is_err());
        fs::create_dir(bin.join("driving-models")).unwrap();
        fs::write(bin.join("driving-models/current.json"), "{}").unwrap();
        freeze(bin, &store, "a").unwrap();
        assert_eq!(
            read(&boot).unwrap().unwrap(),
            json!({"boot":"a","selected":"cd210","failed":true,"failed_model":"k-model"})
        );
        assert_eq!(read(&pending).unwrap().unwrap()["selected"], "k-model");
        fs::create_dir(bin.join("driving-models-k-model")).unwrap();
        let marker = bin.join("driving-models-k-model/current.json");
        fs::write(&marker, "{}").unwrap();
        freeze(bin, &store, "a").unwrap();
        assert_eq!(read(&boot).unwrap().unwrap()["selected"], "cd210");
        // A present but corrupt graph must not poison future boots.
        assert!(freeze_checked(bin, &store, "b", |_| Ok(false)).is_err());
        assert_eq!(read(&boot).unwrap().unwrap()["boot"], "a");
        freeze_checked(bin, &store, "b", |id| Ok(id == "cd210")).unwrap();
        assert_eq!(read(&boot).unwrap().unwrap()["selected"], "cd210");
        freeze(bin, &store, "c").unwrap();
        freeze_checked(bin, &store, "c", |_| {
            panic!("a live model must not be probed again")
        })
        .unwrap();
        assert_eq!(
            read(&boot).unwrap().unwrap(),
            json!({"boot":"c","selected":"k-model"})
        );
        fs::remove_file(marker).unwrap();
        assert!(freeze(bin, &store, "c").is_err());
    }

    #[test]
    fn any_missing_model_falls_back_and_a_packaged_one_is_not_probed() {
        let root = tempfile::tempdir().unwrap();
        let bin = root.path();
        let store = bin.join("store");
        fs::create_dir(&store).unwrap();
        fs::create_dir(bin.join("driving-models")).unwrap();
        fs::write(bin.join("driving-models/current.json"), "{}").unwrap();
        fs::write(
            bin.join("ssikssik-internal-model.json"),
            r#"{"selected":"scarab"}"#,
        )
        .unwrap();
        let pending = store.join("internal-selection.json");
        let path = store.join("internal-boot-selection.json");
        for (id, marker) in [
            ("scarab", "graph.json"),
            ("cheddar", "current.json"),
            ("dtr6", "current.json"),
        ] {
            let choice = json!({"selected":id}).to_string();
            fs::write(&pending, &choice).unwrap();
            assert!(freeze_checked(bin, &store, id, |_| Ok(false)).is_err());
            freeze_checked(bin, &store, id, |probed| {
                assert_eq!(probed, "cd210");
                Ok(true)
            })
            .unwrap();
            assert_eq!(
                read(&path).unwrap().unwrap(),
                json!({"boot":id,"selected":"cd210","failed":true,"failed_model":id})
            );
            assert_eq!(fs::read_to_string(&pending).unwrap(), choice);
            let graph = bin.join(format!("driving-models-{id}"));
            fs::create_dir(&graph).unwrap();
            fs::write(graph.join(marker), "{}").unwrap();
            let next = format!("{id}-next");
            freeze_checked(bin, &store, &next, |_| panic!("no extra boot check")).unwrap();
            assert_eq!(
                read(&path).unwrap().unwrap(),
                json!({"boot":next,"selected":id})
            );
        }
    }

    #[test]
    fn a_saved_choice_applies_without_a_reboot() {
        let root = tempfile::tempdir().unwrap();
        let switch = Switch {
            binaries: root.path().into(),
            store: root.path().join("store"),
            boot: "a".into(),
        };
        fs::create_dir(&switch.store).unwrap();
        for (_, directory, marker) in MODELS.iter().filter(|m| m.0 != "dtr6") {
            fs::create_dir(root.path().join(directory)).unwrap();
            fs::write(root.path().join(directory).join(marker), "{}").unwrap();
        }
        let path = switch.store.join("internal-boot-selection.json");
        let save = |id: &str| {
            fs::write(
                switch.store.join("internal-selection.json"),
                json!({"selected": id}).to_string(),
            )
            .unwrap()
        };
        let frozen = || read(&path).unwrap().unwrap();
        // Nothing saved, or nothing frozen for this boot: leave it alone.
        assert!(!switch.apply().unwrap());
        save("cheddar");
        assert!(!switch.apply().unwrap());
        persist(&switch.store, &json!({"boot":"old","selected":"scarab"})).unwrap();
        assert!(!switch.apply().unwrap());
        persist(&switch.store, &json!({"boot":"a","selected":"scarab"})).unwrap();
        let held = File::create(switch.store.join(".library.lock")).unwrap();
        held.lock().unwrap();
        assert!(!switch.apply().unwrap(), "the web is writing");
        drop(held);
        assert!(switch.apply().unwrap());
        assert_eq!(frozen(), json!({"boot":"a","selected":"cheddar"}));
        assert!(!switch.apply().unwrap());
        // Not packaged or unknown: keep the running model.
        for id in ["dtr6", "../x"] {
            save(id);
            assert!(!switch.apply().unwrap());
        }
        save("springbock");
        assert!(switch.apply().unwrap());
        assert_eq!(frozen()["selected"], "scarab");
        // A model that failed to load is not retried until a reboot, but another is.
        persist(
            &switch.store,
            &json!({"boot":"a","selected":"cd210","failed":true,"failed_model":"scarab"}),
        )
        .unwrap();
        assert!(!switch.apply().unwrap());
        assert_eq!(frozen()["failed"], true);
        save("cd210");
        assert!(!switch.apply().unwrap(), "CD210 is already running");
        assert_eq!(frozen(), json!({"boot":"a","selected":"cd210"}));
        save("k-model");
        assert!(switch.apply().unwrap());
        assert_eq!(frozen(), json!({"boot":"a","selected":"k-model"}));
    }

    #[test]
    fn profile_is_opt_in_and_never_overrides_a_saved_choice() {
        let root = tempfile::tempdir().unwrap();
        let bin = root.path();
        let store = bin.join("store");
        freeze(bin, &store, "a").unwrap();
        assert!(!store.exists());
        for name in ["driving-models", "driving-models-cheddar"] {
            fs::create_dir(bin.join(name)).unwrap();
            fs::write(bin.join(name).join("current.json"), "{}").unwrap();
        }
        fs::write(
            bin.join("ssikssik-internal-model.json"),
            r#"{"selected":"cd210"}"#,
        )
        .unwrap();
        freeze(bin, &store, "a").unwrap();
        let path = store.join("internal-boot-selection.json");
        let pending = store.join("internal-selection.json");
        assert_eq!(read(&path).unwrap().unwrap()["selected"], "cd210");
        fs::write(&pending, r#"{"selected":"cheddar"}"#).unwrap();
        freeze(bin, &store, "a").unwrap();
        assert_eq!(read(&path).unwrap().unwrap()["selected"], "cd210");
        freeze(bin, &store, "b").unwrap();
        let previous = fs::read(&path).unwrap();
        assert_eq!(
            read(&path).unwrap().unwrap(),
            json!({"boot":"b","selected":"cheddar"})
        );
        for value in [
            r#"{"selected":"scarab"}"#,
            r#"{"selected":"dtr6"}"#,
            r#"{"selected":"../x"}"#,
            "bad",
        ] {
            fs::write(&pending, value).unwrap();
            assert!(freeze(bin, &store, "c").is_err());
            assert_eq!(fs::read(&path).unwrap(), previous);
        }
        let graph = bin.join("driving-models-scarab");
        fs::create_dir_all(&graph).unwrap();
        fs::write(&pending, r#"{"selected":"scarab"}"#).unwrap();
        fs::write(graph.join("current.json"), "{}").unwrap();
        assert!(freeze(bin, &store, "c").is_err());
        fs::write(graph.join("graph.json"), "{}").unwrap();
        freeze(bin, &store, "c").unwrap();
        assert_eq!(read(&path).unwrap().unwrap()["selected"], "scarab");
        // A choice saved by the previous release still names Scarab "springbock".
        fs::write(&pending, r#"{"selected":"springbock"}"#).unwrap();
        freeze(bin, &store, "d").unwrap();
        assert_eq!(
            read(&path).unwrap().unwrap(),
            json!({"boot":"d","selected":"scarab"})
        );
        fs::write(&path, "not json").unwrap();
        assert!(freeze(bin, &store, "b").is_err());
    }
}
