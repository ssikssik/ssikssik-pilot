//! Optional binary patches against executables that are already on the device.
//!
//! A release may carry `runtime-patches.json` next to its descriptor. Patches
//! only save download size: every result is checked against the manifest hash,
//! and anything that cannot be patched is fetched as a complete file instead.
use crate::{
    archive, identity, invalid, transport, Artifact, BundleArchive, DeltaAssetV3, Download, Result,
    DELTA_CONCURRENCY,
};
use serde::Deserialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, File},
    io::{BufReader, Read, Seek, SeekFrom},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicUsize, Ordering},
        mpsc,
    },
};

/// Below this, the additional index request is not worth its round trip.
const MIN_FULL_BYTES: u64 = 1024 * 1024;
const MAX_PART_BYTES: u64 = 256 * 1024 * 1024;
const MAX_BASE_BYTES: u64 = 256 * 1024 * 1024;
const WINDOW_LOG_MAX: u32 = 27;
const MAX_BUFFERED_BYTES: u64 = 96 * 1024 * 1024;
const MAX_PANDA_BYTES: u64 = 4 * 1024 * 1024;

#[derive(Debug, Deserialize)]
pub(super) struct Index {
    schema: u32,
    source_commit: String,
    bases: Vec<Base>,
    panda: Option<BundleArchive>,
}

#[derive(Debug, Deserialize)]
struct Base {
    parts: Vec<Part>,
}

#[derive(Debug, Deserialize)]
struct Part {
    name: String,
    sha256: String,
    bytes: u64,
    patches: Vec<Patch>,
}

#[derive(Debug, Deserialize)]
struct Patch {
    base_sha256: String,
    sha256: String,
    offset: u64,
    bytes: u64,
}

#[derive(Debug)]
struct Job {
    target: PathBuf,
    local: PathBuf,
    offset: u64,
    bytes: u64,
}

#[derive(Debug)]
struct PartJob {
    name: String,
    sha256: String,
    bytes: u64,
    jobs: Vec<Job>,
}

#[derive(Debug, Default)]
pub(crate) struct Plan {
    parts: Vec<PartJob>,
    pub panda: Option<BundleArchive>,
    pub index_bytes: u64,
}

impl Plan {
    pub fn bytes(&self) -> u64 {
        self.parts.iter().map(|p| p.bytes).sum()
    }
}

type Missing<'a> = (&'a Artifact, &'a DeltaAssetV3);

/// The compact file contains the exact manifest followed by the optional
/// index. Neither the index nor the transport can override manifest identity.
pub(super) fn compact_manifest(
    base: &str,
    sha: &str,
    path: &Path,
    bytes: u64,
    digest: &str,
    download: &impl Download,
) -> Result<(Index, u64)> {
    use sha2::{Digest, Sha256};
    let tmp = tempfile::tempdir_in(path.parent().ok_or_else(|| invalid("no manifest parent"))?)?;
    let file = tmp.path().join("runtime-patch-info.gz");
    // This is an upper bound, not an exact range length. Keep it below the
    // threshold for split downloads, which require the exact total size.
    let limit = bytes.min(1024 * 1024);
    download.download(&format!("{base}/runtime-patch-info.gz"), &file, limit)?;
    let size = fs::metadata(&file)?.len();
    if size >= bytes || size > limit || bytes > identity::MAX_JSON_BYTES {
        return Err(invalid("invalid compact manifest size"));
    }
    let mut decoder = flate2::read::MultiGzDecoder::new(File::open(file)?);
    let mut manifest = vec![0; bytes as usize];
    decoder.read_exact(&mut manifest)?;
    if format!("{:x}", Sha256::digest(&manifest)) != digest {
        return Err(invalid("compact manifest SHA-256 mismatch"));
    }
    let mut raw = Vec::new();
    decoder
        .take(identity::MAX_JSON_BYTES + 1)
        .read_to_end(&mut raw)?;
    if raw.len() as u64 > identity::MAX_JSON_BYTES {
        return Err(invalid("compact patch index exceeds size limit"));
    }
    let index = validate_index(serde_json::from_slice(&raw)?, sha)?;
    fs::write(path, manifest)?;
    Ok((index, size))
}

/// Choose the published base that needs the fewest downloaded bytes, if any.
#[allow(clippy::too_many_arguments)]
pub(crate) fn plan(
    base_url: &str,
    sha: &str,
    staging: &Path,
    reuse_roots: &[PathBuf],
    missing: &[Missing<'_>],
    panda_only: bool,
    compact: Option<Index>,
    download: &impl Download,
) -> Plan {
    let full: u64 = missing.iter().map(|(_, d)| d.gz_bytes).sum();
    let local = if full >= MIN_FULL_BYTES {
        local_files(reuse_roots, missing)
    } else {
        BTreeMap::new()
    };
    if local.is_empty() && !panda_only {
        return Plan::default();
    }
    let result = match compact {
        Some(index) => Ok((index, 0)),
        None => read_index(base_url, sha, staging, download),
    };
    match result {
        Ok((index, bytes)) => {
            let mut plan = select(&index, &local, missing, full);
            plan.index_bytes = bytes;
            plan.panda = index.panda.filter(|bundle| {
                panda_only
                    && bundle.validate().is_ok()
                    && bundle.release_tag == format!("runtime-{sha}")
                    && bundle.name == "runtime-patch-panda.tar.gz"
                    && bundle.bytes <= MAX_PANDA_BYTES
                    && bundle.unpacked_bytes <= MAX_PANDA_BYTES
            });
            plan
        }
        Err(error) => {
            println!("Runtime patches unavailable, using complete files: {error}");
            Plan::default()
        }
    }
}

fn read_index(
    base_url: &str,
    sha: &str,
    staging: &Path,
    download: &impl Download,
) -> Result<(Index, u64)> {
    let dir = tempfile::Builder::new()
        .prefix(".pending-")
        .tempdir_in(staging)?;
    let path = dir.path().join("runtime-patches.json");
    download.download(
        &format!("{base_url}/runtime-patches.json"),
        &path,
        identity::MAX_JSON_BYTES,
    )?;
    let index = validate_index(identity::read_json(&path)?, sha)?;
    Ok((index, fs::metadata(path)?.len()))
}

fn validate_index(index: Index, sha: &str) -> Result<Index> {
    if index.schema != 1 || index.source_commit != sha {
        return Err(invalid("patch index does not describe this release"));
    }
    for part in index.bases.iter().flat_map(|b| &b.parts) {
        if !identity::safe_token(&part.name, 160)
            || !identity::hex(&part.sha256, 64)
            || part.bytes == 0
            || part.bytes > MAX_PART_BYTES
            || part.patches.iter().any(|p| {
                p.bytes == 0
                    || p.offset
                        .checked_add(p.bytes)
                        .is_none_or(|end| end > part.bytes)
            })
        {
            return Err(invalid("invalid patch part descriptor"));
        }
    }
    Ok(index)
}

/// SHA-256 -> path of the executables this update is about to replace.
fn local_files(reuse_roots: &[PathBuf], missing: &[Missing<'_>]) -> BTreeMap<String, PathBuf> {
    let mut found = BTreeMap::new();
    let mut seen = BTreeSet::new();
    for root in reuse_roots.iter().filter_map(|r| r.canonicalize().ok()) {
        for (artifact, _) in missing {
            let Ok(path) = root.join(&artifact.path).canonicalize() else {
                continue;
            };
            if !path.starts_with(&root)
                || !path
                    .metadata()
                    .is_ok_and(|m| m.is_file() && m.len() <= MAX_BASE_BYTES)
                || !seen.insert(path.clone())
            {
                continue;
            }
            if let Ok(digest) = identity::digest(&path) {
                found.entry(digest).or_insert(path);
            }
        }
    }
    found
}

fn select(
    index: &Index,
    local: &BTreeMap<String, PathBuf>,
    missing: &[Missing<'_>],
    full: u64,
) -> Plan {
    let mut best = Plan::default();
    let mut best_cost = full;
    for base in &index.bases {
        let mut covered = BTreeSet::new();
        let mut parts = Vec::new();
        for part in &base.parts {
            let mut jobs = Vec::new();
            for patch in &part.patches {
                let Some(source) = local.get(&patch.base_sha256) else {
                    continue;
                };
                for (artifact, _) in missing.iter().filter(|(a, _)| a.sha256 == patch.sha256) {
                    if covered.insert(&artifact.path) {
                        jobs.push(Job {
                            target: artifact.path.clone(),
                            local: source.clone(),
                            offset: patch.offset,
                            bytes: patch.bytes,
                        });
                    }
                }
            }
            if !jobs.is_empty() {
                parts.push(PartJob {
                    name: part.name.clone(),
                    sha256: part.sha256.clone(),
                    bytes: part.bytes,
                    jobs,
                });
            }
        }
        let plan = Plan {
            parts,
            ..Plan::default()
        };
        let rest: u64 = missing
            .iter()
            .filter(|(a, _)| !covered.contains(&a.path))
            .map(|(_, d)| d.gz_bytes)
            .sum();
        let cost = plan.bytes().saturating_add(rest);
        if cost < best_cost {
            best_cost = cost;
            best = plan;
        }
    }
    best
}

/// Apply the plan and return the paths that were produced and verified.
#[allow(clippy::too_many_arguments)]
pub(crate) fn apply(
    plan: &Plan,
    base_url: &str,
    dl_dir: &Path,
    staging: &Path,
    missing: &[Missing<'_>],
    download: &impl Download,
    downloaded_bytes: &mut u64,
    downloaded_assets: &mut usize,
) -> Result<BTreeSet<PathBuf>> {
    let assets: BTreeMap<&Path, &DeltaAssetV3> = missing
        .iter()
        .map(|(a, d)| (a.path.as_path(), *d))
        .collect();
    for job in plan.parts.iter().flat_map(|p| &p.jobs) {
        let parent = job
            .target
            .parent()
            .ok_or_else(|| invalid("patched artifact has no parent"))?;
        archive::real_directory(staging, parent)?;
    }
    let next = AtomicUsize::new(0);
    // Keep network workers busy while the caller restores one file at a time
    // in a reusable buffer. Each worker only returns a path and status.
    let mut done = BTreeSet::new();
    let mut buffer = Vec::new();
    std::thread::scope(|scope| {
        let (sender, completed) = mpsc::channel();
        let next = &next;
        for _ in 0..DELTA_CONCURRENCY.min(plan.parts.len()) {
            let sender = sender.clone();
            scope.spawn(move || loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(part) = plan.parts.get(i) else { break };
                let file = dl_dir.join(format!("patch-{i}.part"));
                let fetched = fetch(part, base_url, &file, download);
                if sender.send((part, file, fetched)).is_err() {
                    break;
                }
            });
        }
        drop(sender);
        for (i, (part, file, fetched)) in completed.into_iter().enumerate() {
            match fetched {
                Ok(()) => {
                    *downloaded_bytes = downloaded_bytes.saturating_add(part.bytes);
                    *downloaded_assets += 1;
                    for job in &part.jobs {
                        let target = staging.join(&job.target);
                        let asset = assets[job.target.as_path()];
                        match patch_file(&file, job, &target, asset, &mut buffer) {
                            Ok(()) => {
                                done.insert(job.target.clone());
                            }
                            Err(error) => {
                                println!(
                                    "Runtime patch rejected for {}: {error}",
                                    job.target.display()
                                );
                                let _ = fs::remove_file(&target);
                            }
                        }
                    }
                }
                Err(error) => println!("Runtime patch part {} failed: {error}", part.name),
            }
            let _ = fs::remove_file(&file);
            transport::report(&format!("Changes {}/{}", i + 1, plan.parts.len()));
        }
    });
    Ok(done)
}

fn fetch(part: &PartJob, base_url: &str, file: &Path, download: &impl Download) -> Result<()> {
    download.download(&format!("{base_url}/{}", part.name), file, part.bytes)?;
    if fs::metadata(file)?.len() != part.bytes || identity::digest(file)? != part.sha256 {
        return Err(invalid("patch part bytes or SHA-256 mismatch"));
    }
    Ok(())
}

fn patch_file(
    part: &Path,
    job: &Job,
    target: &Path,
    asset: &DeltaAssetV3,
    buffer: &mut Vec<u8>,
) -> Result<()> {
    use zstd::zstd_safe::{DCtx, DParameter};

    let mut source = File::open(&job.local)?;
    let size = source.metadata()?.len();
    if size > MAX_BASE_BYTES {
        return Err(invalid("patch source exceeds size limit"));
    }
    // Let zstd use the output as its history window instead of allocating
    // another large window for every patch. Stream exceptionally large jobs.
    let total = size.saturating_add(job.bytes).saturating_add(asset.bytes);
    let buffered = total <= MAX_BUFFERED_BYTES;
    let required = if buffered { total } else { size } as usize;
    buffer.clear();
    buffer
        .try_reserve_exact(required)
        .map_err(|_| invalid("cannot allocate patch buffer"))?;
    buffer.resize(required, 0);
    let (base, payload) = buffer.split_at_mut(size as usize);
    source.read_exact(base)?;
    let mut file = File::open(part)?;
    file.seek(SeekFrom::Start(job.offset))?;
    if buffered {
        let (patch, output) = payload.split_at_mut(job.bytes as usize);
        file.read_exact(patch)?;
        let mut decoder =
            DCtx::try_create().ok_or_else(|| invalid("cannot allocate patch decoder"))?;
        decoder
            .set_parameter(DParameter::WindowLogMax(WINDOW_LOG_MAX))
            .map_err(|_| invalid("cannot limit patch window"))?;
        let n = decoder
            .decompress_using_dict(output, patch, base)
            .map_err(|_| invalid("invalid zstd patch"))?;
        return archive::write_verified(
            &mut &output[..n],
            target,
            asset.bytes,
            &asset.sha256,
            asset.executable,
        );
    }
    let input = BufReader::new(file.take(job.bytes));
    let mut decoder = zstd::stream::read::Decoder::with_ref_prefix(input, base)?;
    decoder.window_log_max(WINDOW_LOG_MAX)?;
    archive::write_verified(
        &mut decoder,
        target,
        asset.bytes,
        &asset.sha256,
        asset.executable,
    )
}
