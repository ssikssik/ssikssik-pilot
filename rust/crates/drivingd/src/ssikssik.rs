//! Boot selection and immutable native model contracts for the ssikssik fork.
use crate::{
    internal_model::{self, Model},
    Error,
};
use openpilot_model_runtime::catalog::{Bundle, Catalog, Dtype, Kind, Metadata};
use serde::Deserialize;
use std::{collections::BTreeMap, fs, io::Write, path::Path, sync::LazyLock};

#[derive(Deserialize)]
struct Contract {
    sha256: String,
    metadata: Metadata,
}

static CONTRACTS: LazyLock<BTreeMap<String, Contract>> = LazyLock::new(|| {
    serde_json::from_str(include_str!("../models.json")).expect("built-in model contracts")
});

#[derive(Deserialize)]
struct Selection {
    boot: String,
    selected: String,
}

// The manager freezes this file before launching modeld. Never consume the
// pending UI selection on a restart in the middle of the same drive.
fn resolve(bytes: &[u8], boot: &str) -> Result<&'static Model, Error> {
    let selection: Selection = serde_json::from_slice(bytes)?;
    let id = openpilot_ssikssik::internal_model_id(&selection.selected);
    if boot.is_empty() || selection.boot != boot || !CONTRACTS.contains_key(id) {
        return Err(Error::Contract("missing or stale internal boot selection"));
    }
    internal_model::MODELS
        .iter()
        .find(|model| model.id == id)
        .ok_or(Error::Contract("unsupported internal boot model"))
}

pub fn selected() -> Result<&'static Model, Error> {
    let root =
        openpilot_ssikssik::internal_model_store().ok_or(Error::Contract("no model directory"))?;
    let boot = fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
    resolve(
        &fs::read(root.join("internal-boot-selection.json"))?,
        boot.trim(),
    )
}

/// Keep CD210 for the rest of this boot after `model` failed to load, so that a
/// restart does not try it again. Same record as Python's `mark_failed`.
pub fn mark_failed(model: &Model) -> Result<(), Error> {
    let root =
        openpilot_ssikssik::internal_model_store().ok_or(Error::Contract("no model directory"))?;
    let boot = fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
    record_failure(&root, boot.trim(), model)
}

fn record_failure(root: &Path, boot: &str, model: &Model) -> Result<(), Error> {
    let lock = fs::File::options()
        .create(true)
        .append(true)
        .open(root.join(".library.lock"))?;
    lock.lock()?;
    let path = root.join("internal-boot-selection.json");
    if resolve(&fs::read(&path)?, boot)?.id != model.id || model.id == internal_model::CD210.id {
        return Ok(());
    }
    let temporary = root.join(format!(".internal-boot-{}", std::process::id()));
    let result = (|| {
        let mut file = fs::File::create(&temporary)?;
        let record = serde_json::json!({"boot": boot, "selected": internal_model::CD210.id,
            "failed": true, "failed_model": model.id});
        writeln!(file, "{record}")?;
        file.sync_all()?;
        fs::rename(&temporary, &path)
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    Ok(result?)
}

pub fn metadata(id: &str) -> Result<&'static Metadata, Error> {
    CONTRACTS
        .get(id)
        .map(|contract| &contract.metadata)
        .ok_or(Error::Contract("unknown internal model"))
}

pub(crate) fn validate(id: &str, bundle: &Bundle) -> Result<(), Error> {
    let expected = CONTRACTS
        .get(id)
        .ok_or(Error::Contract("unknown internal model"))?;
    let descriptor = &bundle.descriptor;
    let meta = &descriptor.metadata;
    let recurrent = meta.input_shapes.contains_key("state_img_q");
    let packed = if id == "k-model" {
        crate::navigation::K_PACKED
    } else if recurrent {
        12
    } else {
        524
    };
    if bundle.backend != "qcom-cl"
        || descriptor.kind != Kind::Driving
        || internal_model::identify(bundle).id != id
        || descriptor.sources.get("onnx") != Some(&expected.sha256)
        || meta.model_checkpoint != expected.metadata.model_checkpoint
        || meta.input_shapes != expected.metadata.input_shapes
        || meta.output_shapes != expected.metadata.output_shapes
        || meta.output_slices != expected.metadata.output_slices
        || !descriptor.inputs.iter().any(|t| {
            t.name == "packed_npy_inputs"
                && matches!(t.dtype, Dtype::Float32)
                && t.shape == [packed]
        })
        || !descriptor.outputs.iter().any(|t| {
            t.name == "model"
                && matches!(t.dtype, Dtype::Float32)
                && t.shape == meta.output_shapes["outputs"]
        })
        || [
            "state_img_q",
            "state_desire_q",
            "state_feat_q",
            "state_map_features_q",
            "state_navigation_features_q",
        ]
        .iter()
        .any(|name| {
            let input = descriptor.inputs.iter().find(|t| t.name == *name);
            input.map(|t| &t.shape) != meta.input_shapes.get(*name)
                || input.is_some_and(|t| match *name {
                    "state_img_q" => !matches!(t.dtype, Dtype::Uint8),
                    _ => !matches!(t.dtype, Dtype::Float32),
                })
        })
    {
        return Err(Error::Contract(
            "internal model identity or tensor layout mismatch",
        ));
    }
    Ok(())
}

/// The packaged Scarab, K-model and DTR6 graphs only accept C4 frames.
/// Keep a native full-resolution standby even when eGPU starts successfully.
pub fn standby(selected: &'static Model, camera: [u32; 2]) -> &'static Model {
    match (camera, selected.id) {
        ([1928, 1208], "scarab" | "k-model" | "dtr6") => &internal_model::CD210,
        _ => selected,
    }
}

pub fn load_scarab(base: &Path) -> Result<openpilot_model_runtime::qcom::QcomBundle, Error> {
    if base.file_name() != Some(std::ffi::OsStr::new(internal_model::CD210.directory)) {
        return Err(Error::Contract("expected driving-models base"));
    }
    Ok(openpilot_model_runtime::qcom::QcomBundle::scarab(
        &base.with_file_name("driving-models-scarab"),
    )?)
}

pub fn load(base: &Path, model: &Model) -> Result<Catalog, Error> {
    // The manager passes the original driving-models path. Siblings are
    // compile-time constants and never come from the writable JSON file.
    if base.file_name() != Some(std::ffi::OsStr::new(internal_model::CD210.directory)) {
        return Err(Error::Contract(
            "expected a trusted driving-models base path",
        ));
    }
    let catalog = Catalog::load(&base.with_file_name(model.directory))?;
    let c4 = &catalog.select(Kind::Driving, [1344, 760])?.descriptor;
    if !c4.outputs.iter().any(|t| {
        t.name == "warped" && t.shape == [2, 6, 128, 256] && matches!(t.dtype, Dtype::Uint8)
    }) {
        return Err(Error::Contract("incompatible C4 Jetlink camera layout"));
    }
    for bundle in catalog
        .bundles()
        .iter()
        .filter(|b| b.descriptor.kind == Kind::Driving)
    {
        validate(model.id, bundle)?;
    }
    Ok(catalog)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{parameters, runtime::Decoder, usb_model::Controls};
    use openpilot_model_runtime::catalog::Descriptor;
    use serde_json::json;

    #[test]
    fn standby_respects_packaged_resolutions() {
        for model in &internal_model::MODELS {
            assert_eq!(standby(model, [1344, 760]).id, model.id);
            let expected = match model.id {
                "scarab" | "k-model" | "dtr6" => "cd210",
                id => id,
            };
            assert_eq!(standby(model, [1928, 1208]).id, expected);
        }
    }

    #[test]
    fn only_current_boot_and_supported_models_are_accepted() {
        for id in ["cd210", "scarab", "cheddar", "dtr6", "k-model"] {
            let bytes = serde_json::to_vec(&json!({"boot":"a","selected":id})).unwrap();
            assert_eq!(resolve(&bytes, "a").unwrap().id, id);
            assert!(resolve(&bytes, "b").is_err());
        }
        // A boot frozen by the previous release still names Scarab "springbock".
        let legacy = br#"{"boot":"a","selected":"springbock"}"#;
        assert_eq!(resolve(legacy, "a").unwrap().id, "scarab");
        for invalid in [
            "{}",
            r#"{"boot":"a","selected":"nd"}"#,
            r#"{"boot":"a","selected":"../driving-models"}"#,
            "null",
        ] {
            assert!(resolve(invalid.as_bytes(), "a").is_err());
        }
    }

    #[test]
    fn load_failure_keeps_cd210_for_this_boot_only() {
        let temp = tempfile::tempdir().unwrap();
        let path = temp.path().join("internal-boot-selection.json");
        let model = |id: &str| {
            internal_model::MODELS
                .iter()
                .find(|model| model.id == id)
                .unwrap()
        };
        for id in ["scarab", "cheddar", "dtr6", "k-model"] {
            let frozen = json!({"boot":"a","selected":id}).to_string();
            fs::write(&path, &frozen).unwrap();
            // Another model's failure or an earlier boot changes nothing.
            record_failure(temp.path(), "a", model("cd210")).unwrap();
            assert!(record_failure(temp.path(), "b", model(id)).is_err());
            assert_eq!(fs::read_to_string(&path).unwrap(), frozen);
            record_failure(temp.path(), "a", model(id)).unwrap();
            let bytes = fs::read(&path).unwrap();
            assert_eq!(resolve(&bytes, "a").unwrap().id, "cd210");
            assert_eq!(
                serde_json::from_slice::<serde_json::Value>(&bytes).unwrap(),
                json!({"boot":"a","selected":"cd210","failed":true,"failed_model":id})
            );
        }
        fs::write(&path, r#"{"boot":"a","selected":"springbock"}"#).unwrap();
        record_failure(temp.path(), "a", model("scarab")).unwrap();
        assert_eq!(resolve(&fs::read(&path).unwrap(), "a").unwrap().id, "cd210");
        let names: Vec<_> = fs::read_dir(temp.path())
            .unwrap()
            .map(|entry| entry.unwrap().file_name())
            .collect();
        assert_eq!(names.len(), 2, "{names:?}");
    }

    fn fixture(id: &str) -> Bundle {
        let models: serde_json::Value =
            serde_json::from_str(include_str!("../models.json")).unwrap();
        let metadata = &models[id]["metadata"];
        let mut inputs = vec![];
        let recurrent = !metadata["input_shapes"]["state_img_q"].is_null();
        if recurrent {
            for name in metadata["input_shapes"]
                .as_object()
                .unwrap()
                .keys()
                .map(String::as_str)
                .filter(|name| name.starts_with("state_"))
            {
                inputs.push(
                    json!({"name":name, "dtype":if name=="state_img_q" {"uint8"} else {"float32"},
                    "shape":metadata["input_shapes"][name]}),
                );
            }
        }
        inputs.push(json!({"name":"packed_npy_inputs","dtype":"float32","shape":[if id == "k-model" {65595} else if recurrent {12} else {524}]}));
        let descriptor: Descriptor = serde_json::from_value(json!({
            "version":1,"kind":"driving","camera":[1344,760],"inputs":inputs,
            "nv12":{"stride":1,"y_height":1,"uv_height":1,"bytes":2},
            "outputs":[{"name":"model","dtype":"float32","shape":metadata["output_shapes"]["outputs"]}],
            "sources":{"onnx":models[id]["sha256"]},"metadata":metadata
        })).unwrap();
        Bundle {
            descriptor,
            directory: std::path::PathBuf::new(),
            backend: "qcom-cl".into(),
        }
    }

    #[test]
    fn k_model_requires_both_auxiliary_states_and_its_own_output_width() {
        let mut bundle = fixture("k-model");
        assert!(validate("k-model", &bundle).is_ok());
        assert_eq!(internal_model::identify(&bundle).id, "k-model");
        for name in ["state_map_features_q", "state_navigation_features_q"] {
            let index = bundle
                .descriptor
                .inputs
                .iter()
                .position(|i| i.name == name)
                .unwrap();
            let removed = bundle.descriptor.inputs.remove(index);
            assert!(validate("k-model", &bundle).is_err());
            bundle.descriptor.inputs.insert(index, removed);
        }
        let mut decoder = Decoder::new(metadata("k-model").unwrap()).unwrap();
        let mut output = vec![0.; 18580];
        output[2062..2064].copy_from_slice(&[1., 2.]);
        assert_eq!(
            decoder.decode(&output).unwrap().direct_action,
            Some([1., 2.])
        );
        assert!(decoder.decode(&output[..2580]).is_err());
    }

    #[test]
    fn corrupt_values_do_not_advance_internal_prediction() {
        for id in CONTRACTS.keys() {
            let meta = metadata(id).unwrap();
            let mut decoder = Decoder::new(meta).unwrap();
            let mut values = vec![0.; meta.output_shapes["outputs"][1]];
            assert!(decoder.decode(&values[1..]).is_err());
            for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
                values[meta.output_slices["hidden_state"][0]] = bad;
                assert!(decoder.decode(&values).is_err());
            }
        }
    }

    #[test]
    fn dtr6_plan_and_context_are_internal_only() {
        let controls = Controls {
            speed: 12.,
            lateral_time: 0.3,
            longitudinal_time: 0.8,
            ..Default::default()
        };
        let meta = metadata("dtr6").unwrap();
        let mut decoder = Decoder::new(meta).unwrap();
        let local = decoder.internal_controls(controls, 0.15);
        assert_eq!((local.lateral_time, local.longitudinal_time), (12., 0.25));
        let other = Decoder::new(metadata("scarab").unwrap())
            .unwrap()
            .internal_controls(controls, 0.15);
        assert_eq!((other.lateral_time, other.longitudinal_time), (0.3, 0.8));
        let mut values = vec![0.; 6504];
        let start = meta.output_slices["plan"][0];
        values[meta.output_slices["desired_curvature"][0]] = 99.;
        for i in 0..5 {
            values[start + 991 * i] = i as f32;
        }
        for i in [4, 0, 2, 1, 3] {
            let logit = start + 991 * i + 990;
            values[logit] = 10.;
            let prediction = decoder.decode(&values).unwrap();
            assert_eq!(prediction.plan[0][0], i as f32);
            assert_eq!(prediction.direct_curvature, None);
            assert_eq!(prediction.direct_action, None);
            values[logit] = 0.;
        }
    }

    #[test]
    fn stop_threshold_matches_python_without_modifying_storage() {
        let temp = tempfile::tempdir().unwrap();
        let p = openpilot_params::Params::open(temp.path(), "d").unwrap();
        for (raw, expected) in [
            ("0", 0.1),
            ("-1", 0.1),
            ("50", 0.5),
            ("nan", 0.5),
            ("bad", 0.5),
        ] {
            p.put("VEgoStopping", raw.as_bytes()).unwrap();
            assert_eq!(parameters::stopping_speed(&p).unwrap(), expected);
            assert_eq!(p.get("VEgoStopping").unwrap().unwrap(), raw.as_bytes());
        }
    }

    #[test]
    fn recurrent_state_types_are_part_of_the_model_contract() {
        for name in ["state_img_q", "state_desire_q", "state_feat_q"] {
            let mut bundle = fixture("cheddar");
            assert!(validate("cheddar", &bundle).is_ok());
            bundle
                .descriptor
                .inputs
                .iter_mut()
                .find(|input| input.name == name)
                .unwrap()
                .dtype = Dtype::Float16;
            assert!(validate("cheddar", &bundle).is_err(), "{name}");
        }
    }

    #[test]
    fn reject_substitution_even_when_shapes_are_identical() {
        for id in CONTRACTS.keys() {
            let mut bundle = fixture(id);
            for wanted in CONTRACTS.keys() {
                assert_eq!(validate(wanted, &bundle).is_ok(), wanted == id);
            }
            bundle
                .descriptor
                .sources
                .insert("onnx".into(), "0".repeat(64));
            assert!(validate(id, &bundle).is_err());
            let mut bundle = fixture(id);
            bundle
                .descriptor
                .metadata
                .output_slices
                .get_mut("plan")
                .unwrap()[1] -= 1;
            assert!(validate(id, &bundle).is_err());
            let mut bundle = fixture(id);
            bundle.descriptor.inputs.last_mut().unwrap().shape[0] += 1;
            assert!(validate(id, &bundle).is_err());
        }
    }

    fn sha256_hex(data: &[u8]) -> String {
        const K: [u32; 64] = [
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
            0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
            0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
            0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
            0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
            0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
            0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
            0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
            0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
            0xc67178f2,
        ];
        let mut h: [u32; 8] = [
            0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
            0x5be0cd19,
        ];
        let mut padded = data.to_vec();
        padded.push(0x80);
        while padded.len() % 64 != 56 {
            padded.push(0);
        }
        padded.extend_from_slice(&((data.len() as u64) * 8).to_be_bytes());
        for chunk in padded.chunks_exact(64) {
            let mut w = [0u32; 64];
            for (i, word) in chunk.chunks_exact(4).enumerate() {
                w[i] = u32::from_be_bytes([word[0], word[1], word[2], word[3]]);
            }
            for i in 16..64 {
                let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
                let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
                w[i] = w[i - 16]
                    .wrapping_add(s0)
                    .wrapping_add(w[i - 7])
                    .wrapping_add(s1);
            }
            let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
            for i in 0..64 {
                let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
                let ch = (e & f) ^ ((!e) & g);
                let temp1 = hh
                    .wrapping_add(s1)
                    .wrapping_add(ch)
                    .wrapping_add(K[i])
                    .wrapping_add(w[i]);
                let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
                let maj = (a & b) ^ (a & c) ^ (b & c);
                let temp2 = s0.wrapping_add(maj);
                hh = g;
                g = f;
                f = e;
                e = d.wrapping_add(temp1);
                d = c;
                c = b;
                b = a;
                a = temp1.wrapping_add(temp2);
            }
            for (slot, delta) in h.iter_mut().zip([a, b, c, d, e, f, g, hh]) {
                *slot = slot.wrapping_add(delta);
            }
        }
        h.iter().map(|word| format!("{word:08x}")).collect()
    }

    fn write_c4_catalog(dir: &Path, warped: Option<(&str, Vec<usize>)>) {
        let models: serde_json::Value =
            serde_json::from_str(include_str!("../models.json")).unwrap();
        let entry = &models["cd210"];
        let metadata = &entry["metadata"];
        let out_shape: Vec<usize> =
            serde_json::from_value(metadata["output_shapes"]["outputs"].clone()).unwrap();
        let model_bytes = out_shape.iter().product::<usize>() * 4;
        let packed_bytes = 524 * 4;

        let mut allocations = vec![
            json!({"bytes": packed_bytes, "weight_offset": null}),
            json!({"bytes": model_bytes, "weight_offset": null}),
        ];
        let mut views = vec![
            json!({"allocation": 0, "offset": 0, "bytes": packed_bytes}),
            json!({"allocation": 1, "offset": 0, "bytes": model_bytes}),
        ];
        let mut graph_outputs = vec![json!({"name": "model", "view": 1})];
        let mut pipe_outputs =
            vec![json!({"name": "model", "dtype": "float32", "shape": out_shape})];
        if let Some((dtype, shape)) = warped {
            let item_size = match dtype {
                "uint8" => 1,
                "float16" => 2,
                "float32" => 4,
                _ => panic!("unsupported test dtype {dtype}"),
            };
            let warped_bytes = shape.iter().product::<usize>() * item_size;
            allocations.push(json!({"bytes": warped_bytes, "weight_offset": null}));
            views.push(json!({"allocation": 2, "offset": 0, "bytes": warped_bytes}));
            graph_outputs.push(json!({"name": "warped", "view": 2}));
            pipe_outputs.push(json!({"name": "warped", "dtype": dtype, "shape": shape}));
        }

        let graph_bytes = serde_json::to_vec(&json!({
            "version": 2,
            "backend": "qcom-cl",
            "arch": "a630",
            "weights_sha256": "0".repeat(64),
            "allocations": allocations,
            "views": views,
            "inputs": [{"name": "packed_npy_inputs", "view": 0}],
            "outputs": graph_outputs,
            "kernels": [],
            "calls": [],
            "entrypoints": [
                {"name": "prepare", "start": 0, "end": 0},
                {"name": "policy", "start": 0, "end": 0}
            ]
        }))
        .unwrap();
        let pipeline_bytes = serde_json::to_vec(&json!({
            "version": 1,
            "kind": "driving",
            "camera": [1344, 760],
            "nv12": {"stride": 1408, "y_height": 768, "uv_height": 384, "bytes": 2428928},
            "sources": {"onnx": entry["sha256"]},
            "metadata": metadata,
            "inputs": [{"name": "packed_npy_inputs", "dtype": "float32", "shape": [524]}],
            "outputs": pipe_outputs
        }))
        .unwrap();
        let index_bytes = serde_json::to_vec(&json!({
            "version": 1,
            "bundles": [{
                "kind": "driving",
                "camera": [1344, 760],
                "directory": "c4",
                "graph_sha256": sha256_hex(&graph_bytes),
                "pipeline_sha256": sha256_hex(&pipeline_bytes)
            }]
        }))
        .unwrap();
        let generation = sha256_hex(&index_bytes);
        let c4_dir = dir.join(&generation).join("c4");
        fs::create_dir_all(&c4_dir).unwrap();
        fs::write(c4_dir.join("graph.json"), &graph_bytes).unwrap();
        fs::write(c4_dir.join("pipeline.json"), &pipeline_bytes).unwrap();
        fs::write(dir.join(&generation).join("index.json"), &index_bytes).unwrap();
        fs::write(
            dir.join("current.json"),
            serde_json::to_vec(&json!({"version": 1, "generation": generation})).unwrap(),
        )
        .unwrap();
    }

    #[test]
    fn load_rejects_untrusted_base_and_invalid_warped_output_tensor() {
        assert_eq!(
            sha256_hex(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        let temp = tempfile::tempdir().unwrap();
        let trusted = temp.path().join(internal_model::CD210.directory);
        write_c4_catalog(&trusted, Some(("uint8", vec![2, 6, 128, 256])));

        // Untrusted base file names must be rejected before reading any catalog.
        for bad_base in [
            temp.path().join("other-models"),
            temp.path().join("driving-models-cheddar"),
            Path::new("/").to_path_buf(),
        ] {
            let err = load(&bad_base, &internal_model::CD210).err().unwrap();
            assert!(
                err.to_string().contains("trusted driving-models base path"),
                "{bad_base:?}: {err}"
            );
            assert!(load_scarab(&bad_base).is_err());
        }

        // Valid C4 catalog with uint8 [2, 6, 128, 256] "warped" output loads cleanly.
        assert!(load(&trusted, &internal_model::CD210).is_ok());

        // Missing, wrong-shape, and wrong-dtype "warped" output tensors are rejected.
        for (label, warped) in [
            ("missing", None),
            ("wrong-shape-width", Some(("uint8", vec![2, 6, 128, 255]))),
            ("wrong-shape-batch", Some(("uint8", vec![1, 6, 128, 256]))),
            ("wrong-dtype-f16", Some(("float16", vec![2, 6, 128, 256]))),
            ("wrong-dtype-f32", Some(("float32", vec![2, 6, 128, 256]))),
        ] {
            let case = tempfile::tempdir().unwrap();
            let base = case.path().join(internal_model::CD210.directory);
            write_c4_catalog(&base, warped);
            let err = load(&base, &internal_model::CD210).err().unwrap();
            assert!(
                err.to_string().contains("incompatible C4 Jetlink camera layout"),
                "{label}: {err}"
            );
        }
    }
}
