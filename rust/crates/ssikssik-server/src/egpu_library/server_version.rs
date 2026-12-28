//! Read the last provisioning report. Only the USB owner can confirm an install.
use openpilot_ssikssik::jetson_version::{self, TARGET};
use serde_json::{json, Value};
use std::{fs::File, io::Read, path::Path};

fn report(record: &Value) -> Option<Value> {
    let version = record["version"].as_str()?;
    if !jetson_version::known(version) {
        return None;
    }
    let checked = record["checked"]
        .as_u64()
        .filter(|v| (1..100_000_000_000).contains(v))?;
    let trt11 = record["trt11"] == true;
    let target = jetson_version::target(trt11);
    let state = if version == target {
        if record["automatic"] == true {
            "updated"
        } else {
            "installed"
        }
    } else if let Some(next) = jetson_version::next_for_runtime(version, trt11) {
        if record["queued"] == next {
            "confirming"
        } else {
            "pending"
        }
    } else if jetson_version::newer_for_runtime(version, trt11) {
        "newer"
    } else {
        "unsupported"
    };
    Some(json!({"state": state, "target": target, "version": version, "checked": checked}))
}

pub(super) fn read(path: Option<&Path>) -> Value {
    path.and_then(|p| File::open(p).ok())
        .and_then(|file| serde_json::from_reader::<_, Value>(file.take(65536)).ok())
        .and_then(|record| report(&record))
        .unwrap_or_else(|| json!({"state": "unknown", "target": TARGET}))
}

#[cfg(test)]
mod tests {
    use super::*;
    use jetson_version::{BRIDGE, LETTER_BRIDGE, PATCH_BRIDGE, PREFIX_BRIDGE};
    const LEGACY: &str = "0.10.4-ssikssik-n16.4";

    #[test]
    fn trt11_uses_its_own_status_target() {
        let target = jetson_version::target(true);
        let record = json!({"version": target, "trt11": true, "checked": 1, "automatic": true});
        let result = report(&record).unwrap();
        assert_eq!(result["target"], target);
        assert_eq!(result["state"], "updated");
    }

    #[test]
    fn popup_uses_only_the_last_report_while_usb_is_enabled() {
        let temp = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(temp.path(), "d").unwrap();
        let file = temp.path().join("server-version.json");
        let mut library = json!({});
        let render = |library: &mut Value| {
            openpilot_ssikssik::library(&params, library, false).unwrap();
            super::super::add_server_version(library, Some(&file));
        };
        params.put_bool(openpilot_ssikssik::USB, true).unwrap();
        render(&mut library);
        assert_eq!(
            library["orin_server"],
            json!({"state":"unknown", "target":TARGET})
        );
        assert!(!file.exists());
        std::fs::write(&file, "{").unwrap();
        render(&mut library);
        assert_eq!(library["orin_server"]["state"], "unknown");
        let data = json!({"version": TARGET, "checked": 123}).to_string();
        std::fs::write(&file, &data).unwrap();
        render(&mut library);
        assert_eq!(library["orin_server"]["state"], "installed");
        assert_eq!(library["orin_server"]["version"], TARGET);
        params.put_bool(openpilot_ssikssik::USB, false).unwrap();
        render(&mut library);
        assert!(library.get("orin_server").is_none());
        assert_eq!(std::fs::read_to_string(file).unwrap(), data);
    }

    #[test]
    fn versions_distinguish_queued_and_observed_releases() {
        for (version, queued, automatic, expected) in [
            (TARGET, "", false, "installed"),
            (TARGET, "", true, "updated"),
            (LEGACY, TARGET, false, "pending"),
            (LEGACY, BRIDGE, false, "confirming"),
            (BRIDGE, PATCH_BRIDGE, false, "confirming"),
            ("0.10.4-ssikssik-0.5", "", false, "pending"),
            ("0.10.4-ssikssik-0.5", PATCH_BRIDGE, false, "confirming"),
            ("0.10.4-ssikssik-0.6", "", true, "pending"),
            ("0.10.4-ssikssik-0.6", PATCH_BRIDGE, false, "confirming"),
            ("0.10.4-ssikssik-0.7", "", true, "pending"),
            ("0.10.4-ssikssik-0.7", PATCH_BRIDGE, false, "confirming"),
            ("0.10.4-ssikssik-0.8", PATCH_BRIDGE, false, "confirming"),
            ("0.10.4-ssikssik-0.8.1", "", false, "pending"),
            ("0.10.4-ssikssik-0.8", TARGET, false, "pending"),
            (PATCH_BRIDGE, "", true, "pending"),
            (PATCH_BRIDGE, PREFIX_BRIDGE, false, "confirming"),
            ("0.10.4-ssikssik-0.9.1", "", true, "pending"),
            ("0.10.4-ssikssik-0.9.1", PREFIX_BRIDGE, false, "confirming"),
            (LETTER_BRIDGE, "", true, "pending"),
            // The old receiver needs the 0.9.4 bridge before it accepts the new prefix.
            (LETTER_BRIDGE, TARGET, false, "pending"),
            (LETTER_BRIDGE, PREFIX_BRIDGE, false, "confirming"),
            ("0.10.4-ssikssik-0.9.2a", PREFIX_BRIDGE, false, "confirming"),
            ("0.10.4-ssikssik-0.9.2b", "", false, "pending"),
            ("0.10.4-ssikssik-0.9.2b", PREFIX_BRIDGE, false, "confirming"),
            (PREFIX_BRIDGE, "", true, "pending"),
            (PREFIX_BRIDGE, TARGET, false, "confirming"),
            ("0.11.2-ssikssik-0.9.3b", "", false, "pending"),
            ("0.11.2-ssikssik-0.9.4c", "", false, "pending"),
            ("0.11.2-ssikssik-0.9.8", "", false, "pending"),
            ("0.11.2-ssikssik-0.9.8b", "", false, "newer"),
            ("0.10.4-ssikssik-0.10", "", false, "newer"),
            ("0.10.4-ssikssik-0.4", "", false, "unsupported"),
            ("0.10.4-ssikssik-n16.9", "", false, "unsupported"),
        ] {
            let raw = json!({"version":version,"checked":42,"queued":queued,"automatic":automatic,"private":"omit"});
            assert_eq!(
                report(&raw),
                Some(json!({"state":expected,"version":version,"checked":42,"target":TARGET})),
                "observed {version}, queued {queued}, automatic {automatic}"
            );
        }
    }

    #[test]
    fn invalid_reports_do_not_confirm_an_installation() {
        for checked in [
            json!(true),
            json!(0),
            json!(-1),
            json!(100_000_000_000u64),
            json!(1.5),
            json!("5"),
        ] {
            assert_eq!(report(&json!({"version":TARGET,"checked":checked})), None);
        }
        for version in [
            "",
            "0.10.4-ssikssik-0.06",
            "0.10.4-ssikssik-0.1234567",
            "0.10.4-ssikssik-0.+6",
            "0.10.4-ssikssik-0.6\n",
        ] {
            assert_eq!(report(&json!({"version":version,"checked":2})), None);
        }
    }
}
