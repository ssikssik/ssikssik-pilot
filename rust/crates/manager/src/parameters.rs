use crate::Error;
use openpilot_params::{KeyInfo, Params, KEYS};
use std::path::Path;

pub trait Parameters {
    fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error>;
    fn put(&self, key: &str, value: &[u8]) -> Result<(), Error>;
    fn remove(&self, key: &str) -> Result<(), Error>;
    fn clear(&self, flags: u32) -> Result<(), Error>;
    fn cast_failed(&self, info: &KeyInfo, value: &[u8]) -> Result<(), Error> {
        crate::diagnostics::cast_failed(
            &mut openpilot_logging::producer::Factory::for_runtime()?.logger(),
            info,
            value,
        )
    }
    fn boolean(&self, key: &str) -> Result<bool, Error> {
        Ok(self.get(key)?.as_deref() == Some(b"1"))
    }
    fn put_bool(&self, key: &str, value: bool) -> Result<(), Error> {
        self.put(key, if value { b"1" } else { b"0" })
    }
}
impl Parameters for Params {
    fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
        match Params::get(self, key) {
            Ok(value) => Ok(value.filter(|value| !value.is_empty())),
            Err(openpilot_params::Error::Io(_)) => Ok(None),
            Err(error) => Err(error.into()),
        }
    }
    fn put(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        match Params::put(self, key, value) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn remove(&self, key: &str) -> Result<(), Error> {
        match Params::remove(self, key) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn clear(&self, flags: u32) -> Result<(), Error> {
        match Params::clear(self, flags) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
}

enum DefaultState<'a> {
    Missing,
    Invalid(&'a [u8]),
    Existing,
}

/// Keep failed conversions distinct from absent values so diagnostics precede the write.
fn default_state<'a>(value: Option<&'a [u8]>, info: &KeyInfo) -> DefaultState<'a> {
    let Some(value) = value.filter(|value| !value.is_empty()) else {
        return DefaultState::Missing;
    };
    let invalid = match info.kind {
        1 | 6 => false,
        0 => std::str::from_utf8(value).is_err(),
        2 => !integer_bytes(value),
        3 => !float_bytes(value),
        5 => match std::str::from_utf8(value)
            .ok()
            .and_then(|text| openpilot_logmessaged::JsonValue::parse(text).ok())
        {
            Some(value) => {
                if matches!(value.view(), openpilot_logmessaged::JsonView::Null) {
                    return DefaultState::Missing;
                }
                false
            }
            None => true,
        },
        _ => false,
    };
    if invalid {
        DefaultState::Invalid(value)
    } else {
        DefaultState::Existing
    }
}

pub fn set_defaults(params: &impl Parameters, overwrite: bool) -> Result<(), Error> {
    for info in KEYS {
        if let Some(value) = info.default {
            let raw = if overwrite {
                None
            } else {
                params.get(info.name)?
            };
            let replace = match default_state(raw.as_deref(), info) {
                DefaultState::Missing => true,
                DefaultState::Invalid(bytes) => {
                    params.cast_failed(info, bytes)?;
                    true
                }
                DefaultState::Existing => false,
            };
            if replace {
                params.put(info.name, value.as_bytes())?;
                if overwrite {
                    println!("SetToDefault[{}]={value}", info.name);
                }
            }
        }
    }
    Ok(())
}

/// One-time migration preserves legacy streaming, never legacy DM disablement.
/// Run before filling defaults so an absent migration marker remains observable.
pub fn configure_monitoring(params: &impl Parameters) -> Result<(), Error> {
    if params.get("DriverMonitoringMode")?.is_none() {
        if params.get("SsikssikVisionEnabled")?.is_none() {
            let old = params.get("DisableDM")?.unwrap_or_default();
            let streaming = openpilot_manager_catalog::integer_value("DisableDM", &old)? == 2;
            params.put_bool("SsikssikVisionEnabled", streaming)?;
        }
        params.put("DriverMonitoringMode", b"0")?;
    }
    Ok(())
}

fn parse_int_param(raw: Option<&[u8]>) -> Option<i64> {
    std::str::from_utf8(raw?)
        .ok()
        .and_then(|text| text.trim().parse::<i64>().ok())
}

/// Convert the retired ATC mode and the former add-on toggle before defaults.
pub fn migrate_atc(params: &impl Parameters) -> Result<(), Error> {
    const KEY: &str = "AutoTurnControlRightLaneChange";
    if parse_int_param(params.get("AutoTurnControl")?.as_deref()) == Some(4) {
        // Write the add-on first so interruption leaves the migration retryable.
        if params.get(KEY)?.is_none() {
            params.put(KEY, b"250")?;
        }
        params.put("AutoTurnControl", b"1")?;
    }
    if parse_int_param(params.get(KEY)?.as_deref()) == Some(1) {
        params.put(KEY, b"250")?;
    }
    Ok(())
}

/// carrot's `migrate_lateral_geometry_params`: retire the enable switch
/// without activating a value that was switched off. The ratio is written
/// before the switch is removed so an interruption leaves it retryable.
pub fn migrate_lateral_geometry(params: &impl Parameters) -> Result<(), Error> {
    const SWITCH: &str = "CenterToFrontRatioEnabled";
    if params.get(SWITCH)?.is_some() {
        if !params.boolean(SWITCH)? {
            params.put("CenterToFrontRatio", b"0")?;
        }
        params.remove(SWITCH)?;
    }
    Ok(())
}

/// Enable mid-drive warm Jetlink activation by default once for devices that
/// stored the old default 0 without the migration marker; a later explicit 0 stays.
pub fn migrate_jetlink_join(params: &impl Parameters) -> Result<(), Error> {
    const MARKER: &str = "JetlinkJoinDrivingDefaulted";
    if params.get(MARKER)?.is_none() {
        params.put("JetlinkJoinDriving", b"1")?;
        params.put_bool(MARKER, true)?;
    }
    Ok(())
}

/// Switch the legacy fixed 0.30s default to auto LiveDelay (0) once.
/// Preserves custom values and never overrides a manual 30 set after migration.
pub fn migrate_steer_actuator_delay(params: &impl Parameters) -> Result<(), Error> {
    const MARKER: &str = "SteerActuatorDelayAutoMigrated";
    if params.get(MARKER)?.is_none() {
        if parse_int_param(params.get("SteerActuatorDelay")?.as_deref()) == Some(30) {
            params.put("SteerActuatorDelay", b"0")?;
        }
        params.put_bool(MARKER, true)?;
    }
    Ok(())
}

/// Replace the untouched old `CruiseMaxVals` seeds with the current defaults
/// once. The settings were ignored for a while, so stale seeds would silently
/// raise acceleration when they became active again. Changed values are kept.
pub fn migrate_cruise_accel_defaults(params: &impl Parameters) -> Result<(), Error> {
    const MARKER: &str = "CruiseAccelDefaultsMigrated";
    const VALUES: [(&str, i64, &[u8]); 7] = [
        ("CruiseMaxVals0", 160, b"160"),
        ("CruiseMaxVals1", 200, b"160"),
        ("CruiseMaxVals2", 160, b"120"),
        ("CruiseMaxVals3", 130, b"100"),
        ("CruiseMaxVals4", 110, b"80"),
        ("CruiseMaxVals5", 95, b"70"),
        ("CruiseMaxVals6", 80, b"60"),
    ];
    if params.get(MARKER)?.is_some() {
        return Ok(());
    }
    let mut untouched = true;
    for (key, seed, _) in VALUES {
        untouched &= parse_int_param(params.get(key)?.as_deref()) == Some(seed);
    }
    if untouched {
        for (key, _, value) in VALUES {
            params.put(key, value)?;
        }
    }
    params.put_bool(MARKER, true)?;
    Ok(())
}

pub const DEFAULT_MEMORY_PARAMS_ROOT: &str = "/dev/shm/params";

/// Remove session-scoped `NavDestinationTemporary` from memory-backed Params
/// (`/dev/shm/params` at runtime). Missing keys or inaccessible RAM stores are ignored.
pub fn remove_temporary_nav_destination(memory_params_root: &Path) -> Result<(), Error> {
    match Params::for_runtime_at(memory_params_root) {
        Ok(memory) => match memory.remove("NavDestinationTemporary") {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        },
        Err(openpilot_params::Error::Io(_)) => Ok(()),
        Err(error) => Err(error.into()),
    }
}

/// `jetlink_adapter.migrate_jetlink_params`: `clear_all` removes unregistered files.
/// Publish legacy persistent Jetlink keys before clearing, without clobbering newer targets.
pub fn migrate_jetlink_params(params_dir: &Path) -> Result<(), Error> {
    const MIGRATIONS: &[(&str, &str)] = &[
        ("SsikJetlinkUSB", "SsikssikJetlinkUSB"),
        ("SsikJetlinkModel", "SsikssikJetlinkModel"),
        ("SsikJetlinkSpec", "SsikssikJetlinkSpec"),
    ];
    for &(legacy, key) in MIGRATIONS {
        let old = params_dir.join(legacy);
        let Ok(meta) = std::fs::symlink_metadata(&old) else {
            continue;
        };
        if !meta.file_type().is_file() {
            continue;
        }
        let target = params_dir.join(key);
        match std::fs::hard_link(&old, &target) {
            Ok(()) => {}
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(error) => {
                let bytes = std::fs::read(&old)?;
                match std::fs::OpenOptions::new()
                    .write(true)
                    .create_new(true)
                    .open(&target)
                {
                    Ok(mut file) => {
                        std::io::Write::write_all(&mut file, &bytes)?;
                        file.sync_all()?;
                    }
                    Err(copy_err) if copy_err.kind() == std::io::ErrorKind::AlreadyExists => {}
                    Err(_) => return Err(error.into()),
                }
            }
        }
    }
    Ok(())
}

/// Keep the saved clock and robot modes. Older builds used 0 for the retired C4 layout.
pub fn migrate_new_ui(params: &impl Parameters) -> Result<(), Error> {
    if let Some(raw) = params.get("NewUi")? {
        if std::str::from_utf8(raw.trim_ascii())
            .ok()
            .and_then(|text| text.parse::<i64>().ok())
            == Some(0)
        {
            params.put("NewUi", b"1")?;
        }
    }
    Ok(())
}

pub fn write_onroad(params: &impl Parameters, started: bool) -> Result<(), Error> {
    params.put_bool("IsOnroad", started)?;
    params.put_bool("IsOffroad", !started)
}

fn integer_bytes(bytes: &[u8]) -> bool {
    let value = bytes.trim_ascii();
    let value = match value.first() {
        Some(b'+' | b'-') => &value[1..],
        _ => value,
    };
    let mut previous_digit = false;
    let mut digits = 0_usize;
    for &byte in value {
        if byte.is_ascii_digit() {
            previous_digit = true;
            digits += 1;
        } else if byte == b'_' && previous_digit {
            previous_digit = false;
        } else {
            return false;
        }
    }
    // Python's default decimal conversion limit is 4300 digits.
    previous_digit && digits <= 4300
}
fn float_bytes(bytes: &[u8]) -> bool {
    let Ok(text) = std::str::from_utf8(bytes.trim_ascii()) else {
        return false;
    };
    let bytes = text.as_bytes();
    for (index, &byte) in bytes.iter().enumerate() {
        if byte == b'_'
            && !(index > 0
                && bytes[index - 1].is_ascii_digit()
                && bytes.get(index + 1).is_some_and(u8::is_ascii_digit))
        {
            return false;
        }
    }
    text.replace('_', "").parse::<f64>().is_ok()
}

/// Repair the stored stop threshold before any runtime or settings consumer starts.
pub fn configure_stopping_speed(params: &impl Parameters) -> Result<(), Error> {
    let raw = params.get("VEgoStopping")?.unwrap_or_default();
    let stored = openpilot_calibrationd::parameters::parse_float(&raw).unwrap_or(f64::NAN);
    if let Some(value) = openpilot_control_policy::stopping::speed(stored).repair {
        params.put("VEgoStopping", value.to_string().as_bytes())?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{cell::RefCell, collections::BTreeMap};

    #[derive(Default)]
    struct Store(RefCell<BTreeMap<String, Vec<u8>>>);
    impl Store {
        fn with(entries: &[(&str, &[u8])]) -> Self {
            Self(RefCell::new(
                entries
                    .iter()
                    .map(|(key, value)| ((*key).to_owned(), value.to_vec()))
                    .collect(),
            ))
        }
        fn value(&self, key: &str) -> Option<Vec<u8>> {
            self.0.borrow().get(key).cloned()
        }
    }
    impl Parameters for Store {
        fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
            Ok(self.value(key).filter(|value| !value.is_empty()))
        }
        fn put(&self, key: &str, value: &[u8]) -> Result<(), Error> {
            self.0.borrow_mut().insert(key.to_owned(), value.to_vec());
            Ok(())
        }
        fn remove(&self, key: &str) -> Result<(), Error> {
            self.0.borrow_mut().remove(key);
            Ok(())
        }
        fn clear(&self, _flags: u32) -> Result<(), Error> {
            Ok(())
        }
    }

    #[test]
    fn retired_atc_mode_and_addon_migrate_with_surrounding_whitespace() {
        for mode in [b"4".as_slice(), b"4\n".as_slice(), b" 4 \r\n".as_slice()] {
            let store = Store::with(&[("AutoTurnControl", mode)]);
            migrate_atc(&store).unwrap();
            assert_eq!(store.value("AutoTurnControl").as_deref(), Some(&b"1"[..]));
            assert_eq!(
                store
                    .value("AutoTurnControlRightLaneChange")
                    .as_deref(),
                Some(&b"250"[..])
            );
        }

        // Preserve an explicit existing add-on distance when migrating mode 4.
        let disabled_addon = Store::with(&[
            ("AutoTurnControl", b"4\n"),
            ("AutoTurnControlRightLaneChange", b"0"),
        ]);
        migrate_atc(&disabled_addon).unwrap();
        assert_eq!(
            disabled_addon.value("AutoTurnControl").as_deref(),
            Some(&b"1"[..])
        );
        assert_eq!(
            disabled_addon
                .value("AutoTurnControlRightLaneChange")
                .as_deref(),
            Some(&b"0"[..])
        );

        // Migrate former toggle value 1 (including surrounding whitespace) to 250 m.
        for toggle in [b"1".as_slice(), b"1\n".as_slice(), b" 1\t\r\n".as_slice()] {
            let store = Store::with(&[
                ("AutoTurnControl", b"1"),
                ("AutoTurnControlRightLaneChange", toggle),
            ]);
            migrate_atc(&store).unwrap();
            assert_eq!(
                store
                    .value("AutoTurnControlRightLaneChange")
                    .as_deref(),
                Some(&b"250"[..])
            );
        }

        // Non-matching or malformed values remain untouched.
        for keep in [
            b"0".as_slice(),
            b"2".as_slice(),
            b"500\n".as_slice(),
            b"bad".as_slice(),
            b"\xff".as_slice(),
        ] {
            let store = Store::with(&[
                ("AutoTurnControl", keep),
                ("AutoTurnControlRightLaneChange", keep),
            ]);
            migrate_atc(&store).unwrap();
            assert_eq!(store.value("AutoTurnControl").as_deref(), Some(keep));
            assert_eq!(
                store
                    .value("AutoTurnControlRightLaneChange")
                    .as_deref(),
                Some(keep)
            );
        }
    }

    #[test]
    fn retired_geometry_switch_is_removed_and_a_disabled_ratio_becomes_zero() {
        // Switched off: the stored ratio must not start applying.
        let off = Store::with(&[
            ("CenterToFrontRatioEnabled", b"0"),
            ("CenterToFrontRatio", b"44"),
        ]);
        migrate_lateral_geometry(&off).unwrap();
        assert_eq!(off.value("CenterToFrontRatio").as_deref(), Some(&b"0"[..]));
        assert_eq!(off.value("CenterToFrontRatioEnabled"), None);

        // Switched on: the ratio is kept.
        let on = Store::with(&[
            ("CenterToFrontRatioEnabled", b"1"),
            ("CenterToFrontRatio", b"44"),
        ]);
        migrate_lateral_geometry(&on).unwrap();
        assert_eq!(on.value("CenterToFrontRatio").as_deref(), Some(&b"44"[..]));
        assert_eq!(on.value("CenterToFrontRatioEnabled"), None);

        // No switch: nothing is touched, and a second run changes nothing.
        let none = Store::with(&[("CenterToFrontRatio", b"44")]);
        migrate_lateral_geometry(&none).unwrap();
        migrate_lateral_geometry(&on).unwrap();
        assert_eq!(
            none.value("CenterToFrontRatio").as_deref(),
            Some(&b"44"[..])
        );
        assert_eq!(on.value("CenterToFrontRatio").as_deref(), Some(&b"44"[..]));
    }

    #[test]
    fn steer_actuator_delay_migrates_legacy_30_once_and_keeps_custom_values() {
        let legacy = Store::with(&[("SteerActuatorDelay", b"30")]);
        migrate_steer_actuator_delay(&legacy).unwrap();
        assert_eq!(legacy.value("SteerActuatorDelay").as_deref(), Some(&b"0"[..]));
        assert_eq!(
            legacy.value("SteerActuatorDelayAutoMigrated").as_deref(),
            Some(&b"1"[..])
        );
        // Setting 30 manually after migration must stay 30.
        legacy.put("SteerActuatorDelay", b"30").unwrap();
        migrate_steer_actuator_delay(&legacy).unwrap();
        assert_eq!(legacy.value("SteerActuatorDelay").as_deref(), Some(&b"30"[..]));

        let custom = Store::with(&[("SteerActuatorDelay", b"18")]);
        migrate_steer_actuator_delay(&custom).unwrap();
        assert_eq!(custom.value("SteerActuatorDelay").as_deref(), Some(&b"18"[..]));
        assert_eq!(
            custom.value("SteerActuatorDelayAutoMigrated").as_deref(),
            Some(&b"1"[..])
        );

        let unset = Store::with(&[]);
        migrate_steer_actuator_delay(&unset).unwrap();
        assert_eq!(unset.value("SteerActuatorDelay"), None);
        assert_eq!(
            unset.value("SteerActuatorDelayAutoMigrated").as_deref(),
            Some(&b"1"[..])
        );
    }

    #[test]
    fn untouched_cruise_accel_seeds_migrate_once_and_changed_values_stay() {
        const KEYS: [&str; 7] = [
            "CruiseMaxVals0",
            "CruiseMaxVals1",
            "CruiseMaxVals2",
            "CruiseMaxVals3",
            "CruiseMaxVals4",
            "CruiseMaxVals5",
            "CruiseMaxVals6",
        ];
        const SEED: [&[u8]; 7] = [b"160", b"200", b"160", b"130", b"110", b"95", b"80"];
        const CURRENT: [&[u8]; 7] = [b"160", b"160", b"120", b"100", b"80", b"70", b"60"];
        let write = |store: &Store, values: [&[u8]; 7]| {
            for (key, value) in KEYS.into_iter().zip(values) {
                store.put(key, value).unwrap();
            }
        };
        let check = |store: &Store, values: [&[u8]; 7]| {
            for (key, value) in KEYS.into_iter().zip(values) {
                assert_eq!(store.value(key).as_deref(), Some(value), "{key}");
            }
        };

        let seeded = Store::with(&[]);
        write(&seeded, SEED);
        migrate_cruise_accel_defaults(&seeded).unwrap();
        check(&seeded, CURRENT);
        // Choosing the old numbers afterwards is a driver setting.
        write(&seeded, SEED);
        migrate_cruise_accel_defaults(&seeded).unwrap();
        check(&seeded, SEED);

        let mut custom = SEED;
        custom[6] = b"85";
        let changed = Store::with(&[]);
        write(&changed, custom);
        migrate_cruise_accel_defaults(&changed).unwrap();
        check(&changed, custom);

        let unset = Store::with(&[]);
        migrate_cruise_accel_defaults(&unset).unwrap();
        assert_eq!(unset.value("CruiseMaxVals0"), None);
        assert_eq!(
            unset.value("CruiseAccelDefaultsMigrated").as_deref(),
            Some(&b"1"[..])
        );
    }

    #[test]
    fn wide_turn_guide_defaults_to_assist_and_preserves_saved_modes() {
        let fresh = Store::with(&[]);
        set_defaults(&fresh, false).unwrap();
        assert_eq!(fresh.value("WideTurnGuide").as_deref(), Some(&b"2"[..]));

        for mode in [b"0", b"1", b"2"] {
            let saved = Store::with(&[("WideTurnGuide", mode)]);
            set_defaults(&saved, false).unwrap();
            assert_eq!(saved.value("WideTurnGuide").as_deref(), Some(&mode[..]));
        }
    }

    #[test]
    fn jetlink_join_defaults_on_migrates_once_and_preserves_explicit_opt_out() {
        let new = Store::with(&[]);
        migrate_jetlink_join(&new).unwrap();
        set_defaults(&new, false).unwrap();
        assert_eq!(new.value("JetlinkJoinDriving").as_deref(), Some(&b"1"[..]));
        assert_eq!(
            new.value("JetlinkJoinDrivingDefaulted").as_deref(),
            Some(&b"1"[..])
        );

        let old_zero = Store::with(&[("JetlinkJoinDriving", b"0")]);
        migrate_jetlink_join(&old_zero).unwrap();
        set_defaults(&old_zero, false).unwrap();
        assert_eq!(
            old_zero.value("JetlinkJoinDriving").as_deref(),
            Some(&b"1"[..])
        );

        // An explicit opt-out after the one-time migration stays 0.
        old_zero.put("JetlinkJoinDriving", b"0").unwrap();
        migrate_jetlink_join(&old_zero).unwrap();
        set_defaults(&old_zero, false).unwrap();
        assert_eq!(
            old_zero.value("JetlinkJoinDriving").as_deref(),
            Some(&b"0"[..])
        );
    }

    #[test]
    fn retired_new_ui_zero_migrates_to_one_while_preserving_other_modes() {
        for zero in [b"0".as_slice(), b" 0\n".as_slice()] {
            let store = Store::with(&[("NewUi", zero)]);
            migrate_new_ui(&store).unwrap();
            assert_eq!(store.value("NewUi").as_deref(), Some(&b"1"[..]));
        }
        for keep in [b"1".as_slice(), b"2".as_slice(), b"3".as_slice(), b"bad".as_slice()] {
            let store = Store::with(&[("NewUi", keep)]);
            migrate_new_ui(&store).unwrap();
            assert_eq!(store.value("NewUi").as_deref(), Some(keep));
        }
        let unset = Store::with(&[]);
        migrate_new_ui(&unset).unwrap();
        assert_eq!(unset.value("NewUi"), None);
    }

    #[test]
    fn legacy_jetlink_params_survive_clear_without_clobbering_or_following_symlinks() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        let dir = params.directory();
        std::fs::write(dir.join("SsikJetlinkUSB"), b"1").unwrap();
        std::fs::write(dir.join("SsikJetlinkModel"), br#"{"sha256":"legacy"}"#).unwrap();
        std::fs::write(dir.join("SsikJetlinkSpec"), br#"{"spec":1}"#).unwrap();

        migrate_jetlink_params(dir).unwrap();
        params
            .clear(openpilot_params::CLEAR_ON_MANAGER_START)
            .unwrap();

        assert!(!dir.join("SsikJetlinkUSB").exists());
        assert!(!dir.join("SsikJetlinkModel").exists());
        assert!(!dir.join("SsikJetlinkSpec").exists());
        assert_eq!(params.get("SsikssikJetlinkUSB").unwrap().as_deref(), Some(&b"1"[..]));
        assert_eq!(
            params.get("SsikssikJetlinkModel").unwrap().as_deref(),
            Some(&br#"{"sha256":"legacy"}"#[..])
        );
        assert_eq!(
            params.get("SsikssikJetlinkSpec").unwrap().as_deref(),
            Some(&br#"{"spec":1}"#[..])
        );

        // Existing targets must never be clobbered by older legacy files.
        params.put("SsikssikJetlinkUSB", b"0").unwrap();
        params
            .put("SsikssikJetlinkModel", br#"{"sha256":"newer"}"#)
            .unwrap();
        params.put("SsikssikJetlinkSpec", br#"{"spec":2}"#).unwrap();
        std::fs::write(dir.join("SsikJetlinkUSB"), b"1").unwrap();
        std::fs::write(dir.join("SsikJetlinkModel"), br#"{"sha256":"older"}"#).unwrap();
        std::fs::write(dir.join("SsikJetlinkSpec"), br#"{"spec":1}"#).unwrap();

        migrate_jetlink_params(dir).unwrap();
        assert_eq!(params.get("SsikssikJetlinkUSB").unwrap().as_deref(), Some(&b"0"[..]));
        assert_eq!(
            params.get("SsikssikJetlinkModel").unwrap().as_deref(),
            Some(&br#"{"sha256":"newer"}"#[..])
        );
        assert_eq!(
            params.get("SsikssikJetlinkSpec").unwrap().as_deref(),
            Some(&br#"{"spec":2}"#[..])
        );

        // Legacy symlinks must be ignored.
        let sym_root = tempfile::tempdir().unwrap();
        let sym_params = Params::open(sym_root.path(), "d").unwrap();
        let outside = sym_root.path().join("outside");
        std::fs::write(&outside, b"1").unwrap();
        std::os::unix::fs::symlink(&outside, sym_params.directory().join("SsikJetlinkUSB"))
            .unwrap();
        migrate_jetlink_params(sym_params.directory()).unwrap();
        assert_eq!(sym_params.get("SsikssikJetlinkUSB").unwrap(), None);
    }
}

#[cfg(test)]
#[test]
fn ev4_isolated_profile_preserves_opaque_learning_and_operating_copy() {
    let root = tempfile::tempdir().unwrap();
    let old = Params::open(root.path(), "original").unwrap();
    let keys: &[(&str, &[u8])] = &[
        ("LanguageSetting", b"main_ko"),
        ("IsMetric", b"1"),
        ("EV4ShudderDamping", b"0"),
        ("HyundaiCameraSCC", b"1"),
        ("CalibrationParams", b"\x01\x00\xffcalibration"),
        ("LiveParametersV2", b"\x00parameters"),
        ("LiveTorqueParameters", b"\xfftorque"),
        ("LiveDelay", b"\x01python"),
        ("LiveDelayRust", b"\x02rust"),
    ];
    let copy = Params::open(root.path(), "trial").unwrap();
    for &(name, bytes) in keys {
        old.put(name, bytes).unwrap();
        copy.put(name, &old.get(name).unwrap().unwrap()).unwrap();
    }
    copy.put("AutoTurnControl", b"4").unwrap();
    drop(copy);
    for _ in 0..2 {
        let trial = Params::open(root.path(), "trial").unwrap();
        for flags in [
            openpilot_params::CLEAR_ON_MANAGER_START,
            openpilot_params::CLEAR_ON_ONROAD_TRANSITION,
            openpilot_params::CLEAR_ON_OFFROAD_TRANSITION,
            openpilot_params::CLEAR_ON_IGNITION_ON,
        ] {
            trial.clear(flags).unwrap();
        }
        configure_monitoring(&trial).unwrap();
        migrate_atc(&trial).unwrap();
        migrate_lateral_geometry(&trial).unwrap();
        migrate_jetlink_join(&trial).unwrap();
        migrate_steer_actuator_delay(&trial).unwrap();
        set_defaults(&trial, false).unwrap();
        assert_eq!(trial.get("AutoTurnControl").unwrap().unwrap(), b"1");
        assert_eq!(trial.get("JetlinkJoinDriving").unwrap().unwrap(), b"1");
        for &(name, bytes) in keys {
            assert_eq!(trial.get(name).unwrap().unwrap(), bytes, "{name}");
        }
    }
    Params::open(root.path(), "trial")
        .unwrap()
        .put("LiveDelayRust", b"new")
        .unwrap();
    for &(name, bytes) in keys {
        assert_eq!(old.get(name).unwrap().unwrap(), bytes, "{name}");
    }
}
