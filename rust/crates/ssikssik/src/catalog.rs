//! Dynamic Jetlink model catalog matching `openpilot/jetlink_catalog.py` and
//! `openpilot/jetlink_models.py`. Keeps network I/O out of manager/UI/modeld.
use crate::{internal_model_store, model as builtin_model, ACTIVE, MODELS};
use openpilot_params::{Error, Params};
use serde_json::Value;
use std::{
    collections::{HashMap, HashSet},
    fs::File,
    io::Read,
    path::{Path, PathBuf},
};

pub const URL: &str = "https://raw.githubusercontent.com/ssikssik/ssikssik-jetson/main/models.json";
pub const CACHE_FILENAME: &str = "ssikssik-jetlink-v1.json";
pub const LIMIT: usize = 256 * 1024;
pub const MAX_ROWS: usize = 512;
pub const MAX_SIZE: u64 = 4 << 30;

pub const FAIRY_SHA: &str = "be6030a8b0c6a5a0d8b77675c6f1bd652ccfc32c818fbb914b2bc4a8799345b7";
pub const SPRINGBOCK_SHA: &str = "833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432";
pub const PARALLAX_SHA: &str = "74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9";
pub const PARALLAX_NAME: &str = "Springbok + Parallax V4.2.20";
pub const PARALLAX_SIZE: u64 = 766_236_295;
// V3 still runs the same camera graph. The policy and its weights live on the comma.
pub const PARALLAX_URL: &str =
    "https://upload.shind0.synology.me/models/carrot-parallax-v35-74830595ed4276e9/big_driving_supercombo.onnx";
pub const ETCW_SHA: &str = "613f7910e59f3053c98a8656da8fe65b0a82d203f744e9926f2033b31c662d4a";
pub const ETCW_URL: &str = "https://huggingface.co/datasets/sunnypilot/sunnypilot_models_v1/resolve/main/models/onnx/ETCW%20Driving%20%28November%2021%2C%202026%29/big_driving_supercombo.onnx";
pub const BEHAVIOR_SOURCE: &str =
    "ef60867c007aae2da342f84fb5689e2801a1ff9affacecb32acd9f0a89614332";
pub const BEHAVIOR_SHA: &str = "8850f52401a6a70d0e4666dc0f2040d25fb1c331c87971bd7d659569406b9061";
pub const BEHAVIOR_OFFSET: u64 = 767_063_594;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelEntry {
    pub sha: String,
    pub name: String,
    pub size: u64,
    pub export: Option<String>,
}

#[must_use]
pub fn parallax_entry() -> ModelEntry {
    ModelEntry {
        sha: PARALLAX_SHA.to_owned(),
        name: PARALLAX_NAME.to_owned(),
        size: PARALLAX_SIZE,
        export: Some(PARALLAX_URL.to_owned()),
    }
}

/// The NOO turn engine needs the camera export even when Parallax controls are off.
#[must_use]
pub fn parallax_graph_requested(p: &Params) -> bool {
    p.get_bool("JetlinkOrinNooV8").unwrap_or(false) || parallax_requested(p)
}

#[must_use]
pub fn parallax_requested(p: &Params) -> bool {
    let Ok(Some(bytes)) = p.get("SsikssikCruiseMode") else {
        return false;
    };
    std::str::from_utf8(bytes.trim_ascii())
        .ok()
        .and_then(|s| s.parse::<i32>().ok())
        .is_some_and(|mode| matches!(mode, 1..=3))
}

#[must_use]
pub fn base_sha(sha: &str) -> &str {
    if sha == PARALLAX_SHA {
        SPRINGBOCK_SHA
    } else {
        sha
    }
}

#[must_use]
pub fn effective_sha<'a>(p: &Params, sha: &'a str) -> &'a str {
    let base = base_sha(sha);
    if base == SPRINGBOCK_SHA && parallax_graph_requested(p) {
        PARALLAX_SHA
    } else {
        base
    }
}

/// Built-in export path or direct HTTPS URL from `openpilot/jetlink_models.py`.
/// `None` means the original ONNX is fetched by content hash from comma LFS.
#[must_use]
pub fn builtin_export(sha: &str) -> Option<&'static str> {
    match sha {
        FAIRY_SHA => Some("3f1a78e6-9a79-4d85-b796-1cd573bd5a3a/32768"),
        "d2523a08c8228028358d260368f28c69afbf2b9210a32df4e9afcacb9b528737" => {
            Some("2e54b310-8aec-4921-940d-050e97d73506/24576")
        }
        "bc125a9af33033ded89ac1886e27dbbe296da285275b2eb8fc0b5edb35b56c41" => {
            Some("e0623b24-06b0-46e7-9f2b-79d38cfea203/32768")
        }
        "4372a461bf5f28e4b85d9e9c9606f7c4d20430e195e4bba87b3db7d76c1f776d" => {
            Some("c5a2b4de-7dd6-407d-bb01-051c67e1716e/24576")
        }
        SPRINGBOCK_SHA => {
            Some("96459b27-133d-440c-9c50-3eb0f95bcb58/32768")
        }
        PARALLAX_SHA => Some(PARALLAX_URL),
        "4eca9a8288968bf0a7d2e0d783b2d4cf02438ed189b06d25380872f06ec7c772" => {
            Some("f835f455-7196-4230-b07e-b2108db6ffb5/24576")
        }
        ETCW_SHA => Some(ETCW_URL),
        BEHAVIOR_SHA => Some("2830994e-d7c2-4b46-83df-48d01d2efcd3/24576"),
        "909a140019050a9d7f00db22dd4f4085928d2af9474a82244672ddab964f95a8" => {
            Some("ea2f516f-f758-42be-a245-913bb818a64f/32768")
        }
        "01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a" => {
            Some("96244b1f-6c4e-4adc-848d-eccd0b44b182/12800")
        }
        "479ab23e959685058272f45bc2b87ff3b2314f92f712ef87a5a8fae2782456c5" => Some(
            "https://lunabox.myqnapcloud.com/share.cgi?ssid=ec8b9abb6b5d427b9989c723c326d71e&fid=ec8b9abb6b5d427b9989c723c326d71e&open=normal&ep=",
        ),
        "82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e" => Some(
            "https://lunabox.myqnapcloud.com/share.cgi?ssid=457bbc977e3342c3bb6688927c638312&fid=457bbc977e3342c3bb6688927c638312&open=normal&ep=",
        ),
        "2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a" => Some(
            "https://lunabox.myqnapcloud.com/share.cgi?ssid=a23dac96ecbe45f5b3a3d7dbb420dd3f&fid=a23dac96ecbe45f5b3a3d7dbb420dd3f&open=normal&ep=",
        ),
        "27760d1f4b506c4003d8e9a3b802b5c7eb755762c723b09056dbf0f9ad4cc9f7" => Some(
            "https://lunabox.myqnapcloud.com/share.cgi?ssid=4548806a63b5447f9674e6365772b5b2&fid=4548806a63b5447f9674e6365772b5b2&open=normal&ep=",
        ),
        "5f6ce9e2e401edb76171957b3f5d424a3590dc481b49653a327532c8f418f117" => Some(
            "https://lunabox.myqnapcloud.com/share.cgi?ssid=bee3c7ad1c6a4db595ee257c8c4dadcb&fid=bee3c7ad1c6a4db595ee257c8c4dadcb&open=normal&ep=",
        ),
        "6274eb4a3f3eb7ad1ab341d222bbba2ba709b06645dbbd15ac4971d6cb22ab21" => {
            Some("f22b8b34-0983-4185-a453-a87b73798d61/16384")
        }
        "35976b11be3904eb78e32f7dc55a6abf8e9433ac5aa391a1998f1e9ce001b199" => {
            Some("1365126a-e71e-4778-be00-8ab92dc82c09/12864")
        }
        "ceb38c593005b3338aee4ca057d5ad9ee64c58f8fdba0b41641a9d4cc6c36e36" => {
            Some("6b5b705f-4a05-4f30-9c37-9c51b8dc5ffc/12800")
        }
        "87fe86ca0813c099efddf9173ba503be2e40ea4c5362c36812a44141f4cb07d4" => {
            Some("8d736683-fed4-4e48-96fd-eae5d9d5bc56/12864")
        }
        "404a18cfd86d29637d20c697dfde245bb47c666ae016730ab674c65f4d1e1aa4" => {
            Some("f78ed37d-afad-4dbc-8050-40ea885eedde/12864")
        }
        "c392ba1aa1b4b89e850366024fa6c1beac1f1fdc3a7182e3c3b0234c55e08eeb" => {
            Some("870a4823-d2ec-4b9a-8015-b947e9901fc7/12864")
        }
        "c7b300083b8dd6ce17545ef52edb6b577e3a805e6372f9f9343090604690242f" => {
            Some("1a421175-db71-4e3d-9d62-e2166421b02b/12864")
        }
        "350a47ea36e554fb71634c7361b2c2a2a3da07ecb211a4c6cff3d2c3013d1d82" => {
            Some("26ada517-d522-4c97-b358-c91c34bf40b1/16384")
        }
        _ => None,
    }
}

#[must_use]
pub fn cache_path(storage: &Path) -> PathBuf {
    storage.join(CACHE_FILENAME)
}

#[must_use]
pub fn default_cache_path() -> Option<PathBuf> {
    internal_model_store().map(|dir| cache_path(&dir))
}

fn valid_sha(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

/// Exact port of Python's `r"[a-f0-9-]{36}/[0-9]{1,10}"`.
fn valid_export(value: &str) -> bool {
    let Some((left, right)) = value.split_once('/') else {
        return false;
    };
    left.len() == 36
        && left
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b) || b == b'-')
        && (1..=10).contains(&right.len())
        && right.bytes().all(|b| b.is_ascii_digit())
}

/// Exact character printability matching Python 3.12's `str.isprintable()`
/// across all Unicode scalar values, rejecting control (`Cc`), format (`Cf`),
/// private-use (`Co`), unassigned (`Cn`, e.g. `U+0378`), and non-ASCII
/// separator (`Zl`/`Zp`/`Zs`) code points.
fn is_printable(c: char) -> bool {
    crate::printable::is_printable(c)
}

fn is_printable_name(name: &str) -> bool {
    name.chars().all(is_printable)
}

fn exact_u64(value: &Value) -> Option<u64> {
    // Reject booleans, floats, strings, and negative integers just like Python's `type(size) is int`.
    value.as_u64()
}

/// Validate a dynamic Jetlink catalog snapshot matching `openpilot/jetlink_catalog.py:parse`.
/// Preserves the feed's insertion order rather than sorting by SHA.
pub fn parse(data: &[u8]) -> Result<Vec<ModelEntry>, &'static str> {
    if data.len() > LIMIT {
        return Err("oversized Jetlink catalog");
    }
    let parsed: Value = serde_json::from_slice(data).map_err(|_| "invalid Jetlink catalog")?;
    let Some(rows) = parsed.as_array() else {
        return Err("invalid Jetlink catalog");
    };
    if rows.is_empty() || rows.len() > MAX_ROWS {
        return Err("invalid Jetlink catalog");
    }

    let builtins: HashMap<&str, (&str, u64)> = MODELS
        .iter()
        .map(|&(sha, name, size)| (sha, (name, size)))
        .collect();
    let mut prefixes: HashSet<String> = MODELS
        .iter()
        .map(|&(sha, _, _)| sha[..16].to_owned())
        .collect();
    prefixes.insert(BEHAVIOR_SOURCE[..16].to_owned());
    prefixes.insert(PARALLAX_SHA[..16].to_owned());
    let mut names: HashSet<String> = MODELS
        .iter()
        .map(|&(_, name, _)| name.to_lowercase())
        .collect();
    names.insert(PARALLAX_NAME.to_lowercase());
    let mut seen: HashSet<String> = HashSet::with_capacity(rows.len());
    let mut extra = Vec::new();

    for row in rows {
        let Some(obj) = row.as_object() else {
            return Err("invalid Jetlink model");
        };
        let Some(sha) = obj.get("sha").and_then(Value::as_str) else {
            return Err("invalid or duplicate Jetlink hash");
        };
        if !valid_sha(sha) || !seen.insert(sha.to_owned()) {
            return Err("invalid or duplicate Jetlink hash");
        }
        let size = obj.get("size").and_then(exact_u64);
        if let Some(&(_, builtin_size)) = builtins.get(sha) {
            if size != Some(builtin_size) {
                return Err("built-in model size changed");
            }
            continue;
        }
        if sha == PARALLAX_SHA {
            if size != Some(PARALLAX_SIZE) {
                return Err("built-in model size changed");
            }
            continue;
        }
        // New navigation layouts require client and server support, not just an ONNX.
        if obj.get("jetlink").and_then(Value::as_str) != Some("standard-v1") {
            continue;
        }
        let Some(name) = obj.get("name").and_then(Value::as_str) else {
            return Err("invalid Jetlink entry");
        };
        let char_len = name.chars().count();
        let name_fold = name.to_lowercase();
        let Some(size) = size else {
            return Err("invalid Jetlink entry");
        };
        if !(1..=64).contains(&char_len)
            || !is_printable_name(name)
            || name.trim() != name
            || names.contains(&name_fold)
            || name.to_uppercase().starts_with("N16")
            || name
                .chars()
                .any(|c| matches!(c, '<' | '>' | '&' | '"' | '/' | '\\'))
            || prefixes.contains(&sha[..16])
            || !(1..=MAX_SIZE).contains(&size)
            || obj.contains_key("url")
        {
            return Err("invalid Jetlink entry");
        }
        let export = match obj.get("export") {
            None | Some(Value::Null) => None,
            Some(Value::String(path)) if valid_export(path) => Some(path.clone()),
            Some(_) => return Err("invalid export path"),
        };
        prefixes.insert(sha[..16].to_owned());
        names.insert(name_fold);
        extra.push(ModelEntry {
            sha: sha.to_owned(),
            name: name.to_owned(),
            size,
            export,
        });
    }

    if !builtins.keys().all(|sha| seen.contains(*sha)) {
        return Err("incomplete Jetlink catalog");
    }
    Ok(extra)
}

/// Read and validate `ssikssik-jetlink-v1.json` from `storage`. Returns empty on absence or error.
#[must_use]
pub fn read_additions(storage: &Path) -> Vec<ModelEntry> {
    let path = cache_path(storage);
    let Ok(file) = File::open(path) else {
        return Vec::new();
    };
    let mut bytes = Vec::new();
    if file
        .take((LIMIT + 1) as u64)
        .read_to_end(&mut bytes)
        .is_err()
    {
        return Vec::new();
    }
    parse(&bytes).unwrap_or_default()
}

fn resolve_storage(storage: Option<&Path>) -> Option<PathBuf> {
    storage.map(Path::to_path_buf).or_else(internal_model_store)
}

/// Look up a built-in model (including aliases like `"default"`, `"n16"`) or a validated
/// dynamic `standard-v1` addition in `storage` (defaulting to `internal_model_store()`).
#[must_use]
pub fn model_with_additions(storage: Option<&Path>, key: &str) -> Option<ModelEntry> {
    if key == PARALLAX_SHA {
        return Some(parallax_entry());
    }
    if let Some((sha, name, size)) = builtin_model(key) {
        return Some(ModelEntry {
            sha: sha.to_owned(),
            name: name.to_owned(),
            size,
            export: builtin_export(sha).map(str::to_owned),
        });
    }
    let dir = resolve_storage(storage)?;
    read_additions(&dir)
        .into_iter()
        .find(|entry| entry.sha == key)
}

/// All available models: built-in models in catalog order followed by validated
/// dynamic `standard-v1` additions in feed order (matching `jetlink_models.available_models()`).
#[must_use]
pub fn all_models(storage: Option<&Path>) -> Vec<ModelEntry> {
    let mut entries: Vec<ModelEntry> = MODELS
        .iter()
        .map(|&(sha, name, size)| ModelEntry {
            sha: sha.to_owned(),
            name: name.to_owned(),
            size,
            export: builtin_export(sha).map(str::to_owned),
        })
        .collect();
    if let Some(dir) = resolve_storage(storage) {
        entries.extend(read_additions(&dir));
    }
    entries
}

/// Read the active Jetlink selection from `Params`, supporting both built-in models
/// and validated dynamic `standard-v1` additions. Falls back to `FAIRY` (`default`)
/// whenever `SsikssikJetlinkModel` is missing, malformed, has no `"sha256"`, or
/// references an unknown/expired SHA (matching `openpilot/jetlink_models.py:selected_sha`).
pub fn selected_with_additions(
    p: &Params,
    storage: Option<&Path>,
) -> Result<Option<ModelEntry>, Error> {
    let current = p
        .get(ACTIVE)?
        .and_then(|bytes| serde_json::from_slice::<Value>(&bytes).ok())
        .unwrap_or(Value::Null);
    if let Some(sha) = current.get("sha256").and_then(Value::as_str) {
        if let Some(entry) = model_with_additions(storage, sha).filter(|entry| entry.sha == sha) {
            return Ok(Some(entry));
        }
    }
    Ok(model_with_additions(storage, "default"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn base_rows() -> Vec<Value> {
        MODELS
            .iter()
            .map(|&(sha, name, size)| json!({"sha": sha, "name": name, "size": size}))
            .collect()
    }

    #[test]
    fn valid_standard_v1_additions_preserve_feed_order_and_ignore_non_standard_rows() {
        let mut rows = base_rows();
        // Place a lexicographically larger SHA first to prove feed order is preserved
        // rather than sorted alphabetically by SHA.
        let sha_with_export = "f".repeat(64);
        let sha_lfs = "1".repeat(64);
        let sha_other_layout = "3".repeat(64);
        rows.push(json!({
            "sha": sha_with_export,
            "name": "Future Model 1",
            "size": 766_137_036,
            "jetlink": "standard-v1",
            "export": "01234567-89ab-cdef-0123-456789abcdef/32768",
        }));
        rows.push(json!({
            "sha": sha_lfs,
            "name": "신규 모델 v1",
            "size": 766_000_000,
            "jetlink": "standard-v1",
            "export": null,
        }));
        rows.push(json!({
            "sha": sha_other_layout,
            "name": "N16 Future",
            "size": 814_591_107,
            "jetlink": "nav-v2",
        }));
        let data = serde_json::to_vec(&rows).unwrap();
        let extra = parse(&data).unwrap();
        assert_eq!(
            extra,
            vec![
                ModelEntry {
                    sha: sha_with_export.clone(),
                    name: "Future Model 1".into(),
                    size: 766_137_036,
                    export: Some("01234567-89ab-cdef-0123-456789abcdef/32768".into()),
                },
                ModelEntry {
                    sha: sha_lfs.clone(),
                    name: "신규 모델 v1".into(),
                    size: 766_000_000,
                    export: None,
                },
            ]
        );
        assert!(!extra.iter().any(|entry| entry.sha == sha_other_layout));

        let dir = tempfile::tempdir().unwrap();
        std::fs::write(cache_path(dir.path()), &data).unwrap();
        assert_eq!(
            model_with_additions(Some(dir.path()), &sha_with_export),
            Some(extra[0].clone())
        );
        assert_eq!(
            model_with_additions(Some(dir.path()), "n16").unwrap().name,
            "N16 Nav"
        );
        let all = all_models(Some(dir.path()));
        assert_eq!(all.len(), MODELS.len() + 2);
        assert_eq!(all[0].sha, MODELS[0].0);
        assert_eq!(all[MODELS.len()].sha, sha_with_export);
        assert_eq!(all[MODELS.len() + 1].sha, sha_lfs);
    }

    #[test]
    fn parse_enforces_all_jetlink_catalog_validation_rules() {
        // Oversized (> 256 KiB).
        assert!(parse(&vec![b' '; LIMIT + 1]).is_err());

        // Empty or > 512 rows.
        assert!(parse(b"[]").is_err());
        let mut too_many = base_rows();
        for i in 0..512 {
            too_many.push(json!({
                "sha": format!("{i:064x}"),
                "name": format!("M{i}"),
                "size": 100,
                "jetlink": "other"
            }));
        }
        assert!(parse(&serde_json::to_vec(&too_many).unwrap()).is_err());

        // Incomplete (missing a built-in model).
        let mut incomplete = base_rows();
        incomplete.pop();
        assert!(parse(&serde_json::to_vec(&incomplete).unwrap()).is_err());

        // Built-in model size changed.
        let mut tampered_builtin = base_rows();
        tampered_builtin[0]["size"] = json!(12345);
        assert!(parse(&serde_json::to_vec(&tampered_builtin).unwrap()).is_err());

        // Duplicate hash.
        let mut dup = base_rows();
        dup.push(dup[0].clone());
        assert!(parse(&serde_json::to_vec(&dup).unwrap()).is_err());

        // Reject invalid additions: url field, N16 prefix, forbidden chars, bad sha,
        // prefix collision with BEHAVIOR_SOURCE, size > 4 GiB, size 0, float size,
        // leading/trailing whitespace, control char, duplicate name (case-insensitive),
        // and invalid export regex.
        let cases = vec![
            json!({"sha": "1".repeat(64), "name": "Has Url", "size": 100, "jetlink": "standard-v1", "url": "https://evil.example/x.onnx"}),
            json!({"sha": "1".repeat(64), "name": "n16 sneak", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Bad<Tag>", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Bad/Slash", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": " Leading", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Tab\tName", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Del\x7fChar", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "NBSP\u{00a0}Name", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Zero\u{200b}Width", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Arabic\u{061c}Mark", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Private\u{e000}Use", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Tag\u{e0041}Char", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Nonchar\u{ffff}", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Unassigned\u{0378}Cn", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "springbok", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "x".repeat(65), "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": format!("{}{}", &BEHAVIOR_SOURCE[..16], "0".repeat(48)), "name": "Prefix Collision", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "A".repeat(64), "name": "Uppercase Sha", "size": 100, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Too Big", "size": (4u64 << 30) + 1, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Zero", "size": 0, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Float", "size": 100.0, "jetlink": "standard-v1"}),
            json!({"sha": "1".repeat(64), "name": "Bad Export 1", "size": 100, "jetlink": "standard-v1", "export": "../escape/1"}),
            json!({"sha": "1".repeat(64), "name": "Bad Export 2", "size": 100, "jetlink": "standard-v1", "export": "01234567-89ab-cdef-0123-456789abcdef/12345678901"}),
            json!({"sha": "1".repeat(64), "name": "Bad Export 3", "size": 100, "jetlink": "standard-v1", "export": "short/123"}),
        ];
        for bad in cases {
            let mut rows = base_rows();
            rows.push(bad.clone());
            assert!(
                parse(&serde_json::to_vec(&rows).unwrap()).is_err(),
                "should reject: {bad}"
            );
        }
    }

    #[test]
    fn builtin_exports_match_springbock_etcw_behavior_and_lfs() {
        assert_eq!(
            builtin_export("833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432"),
            Some("96459b27-133d-440c-9c50-3eb0f95bcb58/32768")
        );
        assert_eq!(builtin_export(ETCW_SHA), Some(ETCW_URL));
        assert_eq!(
            builtin_export(BEHAVIOR_SHA),
            Some("2830994e-d7c2-4b46-83df-48d01d2efcd3/24576")
        );
        assert_eq!(
            builtin_export("09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec"),
            None
        );
    }

    #[test]
    fn selected_with_additions_falls_back_to_fairy_on_unknown_stale_or_malformed_slot() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let storage = dir.path().join("models");
        std::fs::create_dir_all(&storage).unwrap();

        let fairy = model_with_additions(Some(&storage), "default").unwrap();
        assert_eq!(fairy.sha, FAIRY_SHA);

        // Missing slot -> FAIRY.
        assert_eq!(
            selected_with_additions(&params, Some(&storage)).unwrap(),
            Some(fairy.clone())
        );

        // Malformed JSON, non-object, missing sha256, alias, and unknown SHA -> FAIRY.
        for payload in [
            "{broken",
            "null",
            "[1, 2]",
            "{}",
            r#"{"sha256":42}"#,
            r#"{"sha256":"n16"}"#,
            r#"{"sha256":"deadbeef"}"#,
            r#"{"sha256":"9999999999999999999999999999999999999999999999999999999999999999"}"#,
        ] {
            params.put(ACTIVE, payload.as_bytes()).unwrap();
            assert_eq!(
                selected_with_additions(&params, Some(&storage)).unwrap(),
                Some(fairy.clone()),
                "payload={payload}"
            );
        }

        // Dynamic addition resolves while present in cache, and falls back to FAIRY once expired/removed.
        let dynamic_sha = "a".repeat(64);
        let mut rows = base_rows();
        rows.push(json!({
            "sha": dynamic_sha,
            "name": "Dynamic Test Model",
            "size": 766_137_036,
            "jetlink": "standard-v1",
        }));
        std::fs::write(cache_path(&storage), serde_json::to_vec(&rows).unwrap()).unwrap();
        params
            .put(
                ACTIVE,
                serde_json::to_vec(
                    &json!({"sha256": dynamic_sha, "displayName": "Dynamic Test Model"}),
                )
                .unwrap()
                .as_slice(),
            )
            .unwrap();
        let resolved = selected_with_additions(&params, Some(&storage))
            .unwrap()
            .unwrap();
        assert_eq!(resolved.sha, dynamic_sha);

        std::fs::remove_file(cache_path(&storage)).unwrap();
        assert_eq!(
            selected_with_additions(&params, Some(&storage)).unwrap(),
            Some(fairy)
        );
    }

    #[test]
    fn parallax_catalog_entry_export_feed_reservation_and_effective_sha() {
        // PARALLAX_SHA is NOT in MODELS (models.json) so remote feeds lacking it stay valid.
        assert!(!MODELS.iter().any(|&(sha, _, _)| sha == PARALLAX_SHA));
        assert_eq!(builtin_export(PARALLAX_SHA), Some(PARALLAX_URL));
        let entry = model_with_additions(None, PARALLAX_SHA).expect("parallax entry");
        assert_eq!(entry, parallax_entry());

        // Remote feed containing matching PARALLAX_SHA row is accepted without adding to extras.
        let mut with_px = base_rows();
        with_px.push(json!({
            "sha": PARALLAX_SHA,
            "name": PARALLAX_NAME,
            "size": PARALLAX_SIZE,
            "jetlink": "standard-v1",
        }));
        assert!(parse(&serde_json::to_vec(&with_px).unwrap())
            .unwrap()
            .is_empty());

        // Remote feed altering PARALLAX_SHA size is rejected.
        let mut bad_size = base_rows();
        bad_size.push(json!({
            "sha": PARALLAX_SHA,
            "name": PARALLAX_NAME,
            "size": PARALLAX_SIZE - 1,
        }));
        assert_eq!(
            parse(&serde_json::to_vec(&bad_size).unwrap()),
            Err("built-in model size changed")
        );

        // Prefix and case-insensitive name collisions with PARALLAX are rejected.
        for bad in [
            json!({
                "sha": format!("{}{}", &PARALLAX_SHA[..16], "0".repeat(48)),
                "name": "Fake Parallax Prefix",
                "size": 100,
                "jetlink": "standard-v1",
            }),
            json!({
                "sha": "5".repeat(64),
                "name": PARALLAX_NAME.to_lowercase(),
                "size": 100,
                "jetlink": "standard-v1",
            }),
        ] {
            let mut rows = base_rows();
            rows.push(bad);
            assert_eq!(
                parse(&serde_json::to_vec(&rows).unwrap()),
                Err("invalid Jetlink entry")
            );
        }

        // parallax_requested / effective_sha / selected_with_additions behavior.
        let dir = tempfile::tempdir().unwrap();
        let p = Params::open(dir.path(), "d").unwrap();
        assert!(!parallax_requested(&p));
        assert_eq!(effective_sha(&p, SPRINGBOCK_SHA), SPRINGBOCK_SHA);
        assert_eq!(effective_sha(&p, PARALLAX_SHA), SPRINGBOCK_SHA);
        assert_eq!(effective_sha(&p, FAIRY_SHA), FAIRY_SHA);

        for mode in [b"1".as_slice(), b"2", b"3"] {
            p.put("SsikssikCruiseMode", mode).unwrap();
            assert!(parallax_requested(&p));
            assert_eq!(effective_sha(&p, SPRINGBOCK_SHA), PARALLAX_SHA);
            assert_eq!(effective_sha(&p, PARALLAX_SHA), PARALLAX_SHA);
            assert_eq!(effective_sha(&p, FAIRY_SHA), FAIRY_SHA);
        }
        for mode in [b"0".as_slice(), b"4", b"bad"] {
            p.put("SsikssikCruiseMode", mode).unwrap();
            assert!(!parallax_requested(&p));
            assert_eq!(effective_sha(&p, SPRINGBOCK_SHA), SPRINGBOCK_SHA);
        }

        p.put(
            ACTIVE,
            serde_json::to_vec(&json!({"sha256": PARALLAX_SHA, "displayName": PARALLAX_NAME}))
                .unwrap()
                .as_slice(),
        )
        .unwrap();
        assert_eq!(
            selected_with_additions(&p, None).unwrap(),
            Some(parallax_entry())
        );
    }
}
