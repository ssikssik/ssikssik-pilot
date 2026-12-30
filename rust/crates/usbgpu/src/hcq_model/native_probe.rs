//! Structural dispatch only. No kernels run and all USB reads return zero.
use super::*;
struct Mock(u64, usize, Option<[u8; 16]>);
impl Host for Mock {
    fn poll(&mut self) -> Result<(), Error> {
        Ok(())
    }
    fn call(
        &mut self,
        kind: crate::hcq_vm::Function,
        a: &[u64],
        m: &mut Memory,
    ) -> Result<u64, Error> {
        self.1 += 1;
        assert!(self.1 < 10000);
        assert_eq!(a[0], 1);
        match kind {
            crate::hcq_vm::Function::Control => {
                m.read(a[5], a[6] as usize)?;
                Ok(a[6])
            }
            crate::hcq_vm::Function::Bulk => {
                let bytes = m.read_mut(a[2], a[3] as usize)?;
                if a[1] == 129 {
                    bytes.fill(0);
                }
                if a[4] != 0 {
                    m.write(a[4], &(a[3] as u32).to_le_bytes())?;
                }
                Ok(0)
            }
        }
    }
}
impl Device for Mock {
    fn scratch_waves(&self) -> Result<u32, Error> {
        Ok(512)
    }
    fn allocate(&mut self, r: Request<'_>) -> Result<Allocation, Error> {
        self.0 += 1;
        Ok(Allocation {
            key: self.0,
            device: self.0 << 32,
            host: (self.0 + 1000) << 32,
            bytes: r.bytes.max(1),
        })
    }
    fn write(&mut self, b: Allocation, offset: u64, data: &[u8]) -> Result<(), Error> {
        assert!(offset + data.len() as u64 <= b.bytes);
        if let (1, Some(timeline)) = (b.key, &mut self.2) {
            let start = offset as usize;
            timeline[start..start + data.len()].copy_from_slice(data);
        }
        Ok(())
    }
    fn read(&mut self, _: Allocation, _: &mut [u8]) -> Result<(), Error> {
        unreachable!()
    }
    fn synchronize(&mut self) -> Result<(), Error> {
        if let Some(bytes) = self.2 {
            let completed = u64::from_le_bytes(bytes[..8].try_into().unwrap());
            let submitted = u64::from_le_bytes(bytes[8..].try_into().unwrap());
            if completed < submitted {
                return Err(Error::Contract(
                    "waiting for a previous worker's submission",
                ));
            }
        }
        Ok(())
    }
}
#[test]
#[ignore = "requires a staged asset tree and original precompiled models"]
fn native_dispatch_without_python() {
    let p = std::path::PathBuf::from(std::env::var_os("SSIKSSIK_NATIVE_PROBE").unwrap());
    let repo = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
    let library = crate::library::Library::for_runtime(&repo);
    let models = library.available().unwrap();
    assert!(!models.is_empty());
    for (key, entry) in models {
        let manifest: crate::model::Manifest =
            serde_json::from_value(entry["egpu"].clone()).unwrap();
        if crate::spt::find(&manifest.sha256).is_some() {
            continue;
        }
        let path = p
            .join("precompiled")
            .join(&manifest.sha256)
            .join("model.pkl");
        println!("Checking {key} ({})", manifest.sha256);
        assert!(manifest.validate());
        assert_eq!(path.metadata().unwrap().len(), manifest.size);
        assert_eq!(
            crate::model_delivery::precompiled::installed(&manifest, &p, &p.join("assets"))
                .unwrap()
                .as_ref(),
            Some(&path)
        );
        let b = crate::worker_artifact::bind(&path, &p.join("assets")).unwrap();
        assert!(!b.is_python_fallback());
        let a = crate::worker_artifact::prepare(
            &path,
            b.root(),
            [1344, 760],
            Some(b.manifest_sha256()),
        )
        .unwrap();
        let mut model = Model::load(&a.descriptor, &path, Mock(0, 0, None)).unwrap();
        model.run().unwrap();
        model.run().unwrap();
        assert!(model.device.1 > 0);
        println!("USB calls {}", model.device.1);
        model.reset_recurrent().unwrap();
        assert_eq!(
            model.output_size("outputs").unwrap(),
            a.info.output_count * 4
        );
    }
}

#[test]
fn first_warp_ignores_stale_vram_only_at_allocation() {
    use sha2::{Digest, Sha256};
    let file = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(file.path(), b"x").unwrap();
    let descriptor = serde_json::json!({
        "version":2, "model_sha256":format!("{:x}", Sha256::digest(b"x")), "model_bytes":1,
        "kernel_count":1, "arguments":[], "argument_values":[], "parameters":[], "patches":[],
        "dispatcher":[{"op":{"kind":"noop"}, "src":[]}],
        "buffers":[{"kind":"placeholder","tag":"timeline","device":"AMD","elements":2,
                    "bytes":16,"host":false,"cpu_access":true,"uncached":false}],
        "bindings":[{"name":"new_img","shape":[1],"bytes":1,"dtype":"uint8","output":false}]
    });
    let mut stale = [0; 16];
    stale[..8].copy_from_slice(&41u64.to_le_bytes());
    stale[8..].copy_from_slice(&42u64.to_le_bytes());
    let mut model = Model::load(
        &serde_json::to_vec(&descriptor).unwrap(),
        file.path(),
        Mock(0, 0, Some(stale)),
    )
    .unwrap();
    model.prepare_input("new_img", |_, _| Ok(())).unwrap();
    assert_eq!(model.device.2, Some([0; 16]));
    model.device.2 = Some(stale);
    assert!(model.prepare_input("new_img", |_, _| Ok(())).is_err());
}

#[derive(Default)]
struct UploadProbe {
    queue: bool,
    fail_submit: bool,
    fail_wait: bool,
    fail_drain: bool,
    events: Vec<(&'static str, u64, usize)>,
}
impl Host for UploadProbe {
    fn poll(&mut self) -> Result<(), Error> {
        Ok(())
    }
    fn call(
        &mut self,
        _: crate::hcq_vm::Function,
        _: &[u64],
        _: &mut Memory,
    ) -> Result<u64, Error> {
        unreachable!()
    }
}
impl Device for UploadProbe {
    fn allocate(&mut self, r: Request<'_>) -> Result<Allocation, Error> {
        assert!(r.cpu_access);
        Ok(Allocation {
            key: 1,
            device: 4096,
            host: 8192,
            bytes: r.bytes,
        })
    }
    fn try_upload_weight(
        &mut self,
        _: Allocation,
        offset: u64,
        data: &[u8],
    ) -> Result<bool, Error> {
        if self.fail_submit {
            return Err(Error::Contract("submit failed"));
        }
        if self.queue {
            self.events.push(("dma", offset, data.len()));
        }
        Ok(self.queue)
    }
    fn write(&mut self, _: Allocation, offset: u64, data: &[u8]) -> Result<(), Error> {
        self.events.push(("write", offset, data.len()));
        Ok(())
    }
    fn synchronize(&mut self) -> Result<(), Error> {
        if self.fail_wait || (self.fail_drain && self.events.iter().any(|e| e.0 == "dma")) {
            return Err(Error::Contract("wait failed"));
        }
        self.events.push(("sync", 0, 0));
        Ok(())
    }
    fn read(&mut self, _: Allocation, _: &mut [u8]) -> Result<(), Error> {
        unreachable!()
    }
}

#[test]
fn mapped_weights_use_dma_and_finish_before_patch() {
    use sha2::{Digest, Sha256};
    let file = tempfile::NamedTempFile::new().unwrap();
    let chunk = 256 << 10;
    let tail = 64 << 10;
    let bytes = vec![5u8; chunk + tail];
    std::fs::write(file.path(), &bytes).unwrap();
    let sha = format!("{:x}", Sha256::digest(&bytes));
    let blob = serde_json::json!({"offset":0,"bytes":bytes.len(),"sha256":sha});
    let descriptor = serde_json::json!({
        "version":2,"model_sha256":sha,"model_bytes":bytes.len(),"kernel_count":1,
        "arguments":[],"argument_values":[],"parameters":[],"bindings":[],
        "dispatcher":[{"op":{"kind":"noop"},"src":[]}],
        "buffers":[{"kind":"allocation","bytes":bytes.len(),"host":false,
                    "cpu_access":true,"uncached":false,"initial":blob}],
        "patches":[{"kind":"blob","view":{"buffer":0,"offset":0},"blob":blob}]
    });
    let load = |probe| {
        Model::load(
            &serde_json::to_vec(&descriptor).unwrap(),
            file.path(),
            probe,
        )
    };
    let direct = load(UploadProbe::default()).unwrap();
    let writes = [("write", 0, chunk), ("write", chunk as u64, tail)];
    assert_eq!(direct.device.events, writes.repeat(2));
    let dma = || UploadProbe {
        queue: true,
        ..Default::default()
    };
    let copied = load(dma()).unwrap();
    assert_eq!(
        copied.device.events,
        [
            ("dma", 0, chunk),
            writes[1],
            ("sync", 0, 0),
            writes[0],
            writes[1]
        ]
    );
    assert!(matches!(
        load(UploadProbe {
            fail_submit: true,
            ..dma()
        }),
        Err(Error::Contract("submit failed"))
    ));
    assert!(matches!(
        load(UploadProbe {
            fail_wait: true,
            ..dma()
        }),
        Err(Error::Contract("wait failed"))
    ));
}

#[test]
fn reset_drains_staged_zeroes_and_never_retries_a_failed_copy() {
    use sha2::{Digest, Sha256};
    let file = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(file.path(), b"x").unwrap();
    let chunk = 256 << 10;
    let bytes = chunk + 4;
    let descriptor = serde_json::json!({
        "version":2, "model_sha256":format!("{:x}", Sha256::digest(b"x")), "model_bytes":1,
        "kernel_count":1, "arguments":[], "argument_values":[], "parameters":[], "patches":[],
        "dispatcher":[{"op":{"kind":"noop"}, "src":[]}], "buffers":[],
        "bindings":[
            {"name":"state_feat_q","shape":[bytes],"bytes":bytes,"dtype":"uint8","output":false},
            {"name":"next_state_feat_q","shape":[bytes],"bytes":bytes,"dtype":"uint8","output":true,"alias":0},
            {"name":"new_img","shape":[8],"bytes":8,"dtype":"uint8","output":false},
            {"name":"state_output","shape":[8],"bytes":8,"dtype":"uint8","output":true}
        ]
    });
    let load = |queue| {
        let mut model = Model::load(
            &serde_json::to_vec(&descriptor).unwrap(),
            file.path(),
            UploadProbe::default(),
        )
        .unwrap();
        model.device.queue = queue;
        model.device.events.clear();
        model
    };
    let mut direct = load(false);
    direct.reset_recurrent().unwrap();
    let sync = ("sync", 0, 0);
    let tail = ("write", chunk as u64, 4);
    assert_eq!(direct.device.events, [sync, ("write", 0, chunk), tail]);

    let mut queued = load(true);
    queued.reset_recurrent().unwrap();
    assert_eq!(queued.device.events, [sync, ("dma", 0, chunk), tail, sync]);

    let mut failed = load(true);
    failed.device.fail_submit = true;
    assert!(failed.reset_recurrent().is_err());
    assert_eq!(failed.device.events, [sync]);
    assert!(failed.failed);

    let mut drain = load(true);
    drain.device.fail_drain = true;
    assert!(drain.reset_recurrent().is_err());
    assert!(drain.failed);
    assert_eq!(drain.device.events, [sync, ("dma", 0, chunk), tail]);
}
