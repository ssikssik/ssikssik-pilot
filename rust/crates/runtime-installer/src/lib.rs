mod activation;
mod archive;
mod companions;
mod identity;
mod patches;
pub mod prebuilt;
pub mod transaction;
mod transport;
mod web_transfer;

use identity::{
    Artifact, BundleArchive, DeltaAssetV3, Descriptor, DescriptorV1, DescriptorV2, DescriptorV3,
    Manifest, MAX_JSON_BYTES,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, File, OpenOptions},
    os::unix::fs::{symlink, PermissionsExt},
    path::{Component, Path, PathBuf},
    process::Command,
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Mutex,
    },
};
pub use transport::{CurlDownload, Download};

const DELTA_MAX_FILES: usize = 24;
const DELTA_CONCURRENCY: usize = 4;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("{0}")]
    Invalid(String),
    #[error("runtime release asset not found (HTTP 404): {0}")]
    NotFound(String),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
}
pub type Result<T> = std::result::Result<T, Error>;

#[derive(Debug)]
pub struct Options {
    pub root: PathBuf,
    pub check: bool,
    pub offline: Option<(PathBuf, PathBuf)>,
    pub reuse_roots: Vec<PathBuf>,
    pub reserve_bytes: u64,
}
const DEFAULT_RESERVE: u64 = 2 * 1024 * 1024 * 1024;
pub(crate) const CACHED_ARCHIVE: &str = ".archive.tar.gz";

impl Options {
    pub fn parse(args: impl Iterator<Item = std::ffi::OsString>) -> Result<Self> {
        let mut args = args;
        let mut root = None;
        let mut archive = None;
        let mut descriptor = None;
        let mut reuse_roots = Vec::new();
        let mut check = false;
        let mut reserve_bytes = DEFAULT_RESERVE;
        while let Some(arg) = args.next() {
            match arg.to_str() {
                Some("--root") if root.is_none() => root = Some(PathBuf::from(value(&mut args)?)),
                Some("--archive") if archive.is_none() => archive = Some(PathBuf::from(value(&mut args)?)),
                Some("--descriptor") if descriptor.is_none() => descriptor = Some(PathBuf::from(value(&mut args)?)),
                Some("--reuse-from") => reuse_roots.push(PathBuf::from(value(&mut args)?)),
                Some("--reserve-bytes") => reserve_bytes = value(&mut args)?.to_str().ok_or_else(|| invalid("invalid reserve"))?.parse().map_err(|_| invalid("invalid reserve"))?,
                Some("--check") if !check => check = true,
                _ => return Err(invalid("usage: openpilot-runtime-install --root ROOT [--check | --archive PATH --descriptor PATH] [--reuse-from PATH]... [--reserve-bytes BYTES]")),
            }
        }
        let offline = match (archive, descriptor) {
            (Some(a), Some(d)) if !check => Some((a, d)),
            (None, None) => None,
            _ => {
                return Err(invalid(
                    "--archive and --descriptor must be provided together without --check",
                ))
            }
        };
        Ok(Self {
            root: root.ok_or_else(|| invalid("--root is required"))?,
            check,
            offline,
            reuse_roots,
            reserve_bytes,
        })
    }
}
fn value(args: &mut impl Iterator<Item = std::ffi::OsString>) -> Result<std::ffi::OsString> {
    args.next()
        .ok_or_else(|| invalid("argument requires a value"))
}
pub(crate) fn invalid(message: impl Into<String>) -> Error {
    Error::Invalid(message.into())
}

pub fn run(options: &Options, download: &impl Download) -> Result<()> {
    run_with_cache(options, download, None)
}

// Staged updates replace the temporary checkout on retry. The caller holds
// the staging lock, so the download cache can live beside that checkout.
fn run_with_cache(options: &Options, download: &impl Download, persistent: Option<&Path>) -> Result<()> {
    use std::os::unix::fs::OpenOptionsExt;
    let root = options.root.canonicalize()?;
    let sha = checkout_sha(&root)?;
    archive::real_directory(&root, Path::new("rust"))?;
    let flags = i32::try_from(rustix::fs::OFlags::NOFOLLOW.bits())
        .map_err(|_| invalid("unsupported no-follow flag"))?;
    let lock = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(false)
        .custom_flags(flags)
        .open(root.join("rust/.runtime-install.lock"))?;
    rustix::fs::flock(&lock, rustix::fs::FlockOperation::LockExclusive)
        .map_err(std::io::Error::from)?;
    activation::recover(&root)?;
    if check_installed(&root, &sha).is_ok() {
        return Ok(());
    }
    if options.check {
        return check_installed(&root, &sha);
    }
    ensure_space(&root, options.reserve_bytes, MAX_JSON_BYTES)?;
    let packages = archive::real_directory(&root, Path::new("rust/.runtime-packages"))?;
    let cache_parent = persistent.unwrap_or(&packages);
    activation::clean_pending(&packages)?;
    activation::clean_orphans(&root)?;
    let staging = tempfile::Builder::new()
        .prefix(".pending-")
        .tempdir_in(&packages)?;
    let descriptor_path = staging.path().join(".runtime-release.json");
    let base =
        format!("https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-{sha}");
    match &options.offline {
        Some((_, descriptor)) => copy_bounded(descriptor, &descriptor_path, MAX_JSON_BYTES)?,
        None => download.download(
            &format!("{base}/runtime-release.json"),
            &descriptor_path,
            MAX_JSON_BYTES,
        )?,
    }
    let descriptor: Descriptor = identity::read_json(&descriptor_path)?;
    descriptor.validate(&sha)?;
    match &descriptor {
        Descriptor::V1(v1) => install_v1(&root, staging.path(), &base, v1, options, download)?,
        Descriptor::V2(v2) => {
            if options.offline.is_some() {
                return Err(invalid(
                    "schema 2 runtime releases do not use --archive offline mode",
                ));
            }
            let mut reuse_roots = options.reuse_roots.clone();
            reuse_roots.push(root.clone());
            install_v2(
                &root,
                cache_parent,
                staging.path(),
                &base,
                &sha,
                v2,
                &reuse_roots,
                options.reserve_bytes,
                download,
            )?;
        }
        Descriptor::V3(v3) => {
            if options.offline.is_some() {
                return Err(invalid(
                    "schema 3 runtime releases do not use --archive offline mode",
                ));
            }
            let mut reuse_roots = options.reuse_roots.clone();
            reuse_roots.push(root.clone());
            install_v3(
                &root,
                cache_parent,
                staging.path(),
                &base,
                &sha,
                v3,
                &reuse_roots,
                options.reserve_bytes,
                download,
            )?;
        }
    }
    web_transfer::applying();
    let manifest = identity::verify_generation(staging.path(), &descriptor)?;
    activation::activate(&root, staging, &descriptor, manifest)?;
    let _ = fs::remove_dir_all(cache_parent.join(".companion-cache"));
    Ok(())
}

fn install_v1(
    root: &Path,
    staging: &Path,
    base: &str,
    descriptor: &DescriptorV1,
    options: &Options,
    download: &impl Download,
) -> Result<()> {
    let archive_path = staging.join(CACHED_ARCHIVE);
    let source_growth = descriptor.archive.unpacked_bytes.min(128 * 1024 * 1024);
    let growth = descriptor
        .archive
        .bytes
        .checked_add(descriptor.archive.unpacked_bytes)
        .and_then(|n| n.checked_add(source_growth))
        .ok_or_else(|| invalid("package size overflow"))?;
    ensure_space(root, options.reserve_bytes, growth)?;
    match &options.offline {
        Some((archive, _)) => copy_bounded(archive, &archive_path, descriptor.archive.bytes)?,
        None => download.download(
            &format!("{base}/{}", descriptor.archive.name),
            &archive_path,
            descriptor.archive.bytes,
        )?,
    }
    if fs::metadata(&archive_path)?.len() != descriptor.archive.bytes
        || identity::digest(&archive_path)? != descriptor.archive.sha256
    {
        return Err(invalid("archive bytes or SHA-256 mismatch"));
    }
    // Keep exactly this generation's verified compressed package for offline
    // repair. The space reservation above already includes these bytes; normal
    // generation cleanup also retires the cache with its owning generation.
    web_transfer::applying();
    archive::extract(&archive_path, staging, descriptor)
}

#[allow(clippy::too_many_arguments)]
fn install_v2(
    root: &Path,
    cache_parent: &Path,
    staging: &Path,
    base: &str,
    sha: &str,
    descriptor: &DescriptorV2,
    reuse_roots: &[PathBuf],
    reserve_bytes: u64,
    download: &impl Download,
) -> Result<()> {
    let delta_files: BTreeMap<PathBuf, DeltaAssetV3> = descriptor
        .delta_files
        .iter()
        .map(|(path, asset)| {
            (
                path.clone(),
                DeltaAssetV3 {
                    release_tag: None,
                    asset: asset.asset.clone(),
                    sha256: asset.sha256.clone(),
                    gz_sha256: asset.gz_sha256.clone(),
                    gz_bytes: asset.gz_bytes,
                    bytes: asset.bytes,
                    executable: asset.executable,
                },
            )
        })
        .collect();
    install_incremental(
        root,
        cache_parent,
        staging,
        base,
        sha,
        &descriptor.manifest_sha256,
        descriptor.manifest_bytes,
        descriptor.unpacked_bytes,
        &descriptor.bundles.companions,
        Some(&descriptor.bundles.binaries),
        descriptor.bundles.metadata.as_ref(),
        &delta_files,
        reuse_roots,
        reserve_bytes,
        download,
    )
}

#[allow(clippy::too_many_arguments)]
fn install_v3(
    root: &Path,
    cache_parent: &Path,
    staging: &Path,
    base: &str,
    sha: &str,
    descriptor: &DescriptorV3,
    reuse_roots: &[PathBuf],
    reserve_bytes: u64,
    download: &impl Download,
) -> Result<()> {
    install_incremental(
        root,
        cache_parent,
        staging,
        base,
        sha,
        &descriptor.manifest_sha256,
        descriptor.manifest_bytes,
        descriptor.unpacked_bytes,
        &descriptor.bundles.companions,
        descriptor.bundles.binaries.as_ref(),
        descriptor.bundles.metadata.as_ref(),
        &descriptor.delta_files,
        reuse_roots,
        reserve_bytes,
        download,
    )
}

#[allow(clippy::too_many_arguments)]
fn install_incremental(
    root: &Path,
    cache_parent: &Path,
    staging: &Path,
    base: &str,
    sha: &str,
    manifest_sha256: &str,
    manifest_bytes: u64,
    unpacked_bytes: u64,
    companions_bundle: &BundleArchive,
    binaries_bundle: Option<&BundleArchive>,
    descriptor_metadata_bundle: Option<&BundleArchive>,
    delta_files: &BTreeMap<PathBuf, DeltaAssetV3>,
    reuse_roots: &[PathBuf],
    reserve_bytes: u64,
    download: &impl Download,
) -> Result<()> {
    archive::real_directory(staging, Path::new("rust"))?;
    let manifest_path = staging.join("rust/runtime-manifest.json");
    let compact = if binaries_bundle.is_none() && manifest_bytes >= 64 * 1024 {
        match patches::compact_manifest(
            base,
            sha,
            &manifest_path,
            manifest_bytes,
            manifest_sha256,
            download,
        ) {
            Ok(result) => Some(result),
            Err(error) => {
                println!("Compact update info unavailable, using standalone manifest: {error}");
                None
            }
        }
    } else {
        None
    };
    let (compact_index, info_bytes) = if let Some((index, bytes)) = compact {
        (Some(index), bytes)
    } else {
        download.download(
            &format!("{base}/runtime-manifest.json"),
            &manifest_path,
            manifest_bytes,
        )?;
        (None, manifest_bytes)
    };
    if fs::metadata(&manifest_path)?.len() != manifest_bytes
        || identity::digest(&manifest_path)? != manifest_sha256
    {
        return Err(invalid("runtime manifest bytes or SHA-256 mismatch"));
    }
    let manifest: Manifest = identity::read_json(&manifest_path)?;
    manifest.validate(sha)?;

    let placed = reuse_matching_files(staging, &manifest, reuse_roots, delta_files)?;
    let mut missing_companions = Vec::new();
    let mut missing_delta = Vec::new();
    let mut missing_metadata = Vec::new();
    for artifact in &manifest.files {
        if placed.contains(&artifact.path) {
            continue;
        }
        if let Some(delta) = delta_files.get(&artifact.path) {
            if delta.sha256 != artifact.sha256 || delta.executable != artifact.executable {
                return Err(invalid(format!(
                    "delta asset metadata disagrees with manifest: {}",
                    artifact.path.display()
                )));
            }
            missing_delta.push((artifact, delta));
        } else if identity::is_metadata_artifact(&artifact.path) {
            missing_metadata.push(artifact);
        } else {
            missing_companions.push(artifact);
        }
    }

    let parts = companions::plan(companions_bundle, staging, &missing_companions, download)?;
    let cache = archive::real_directory(cache_parent, Path::new(".companion-cache"))?;
    let remaining = companions::prepare(&cache, &parts)?;
    let delta_gz_total: u64 = missing_delta
        .iter()
        .try_fold(0_u64, |acc, (_, delta)| acc.checked_add(delta.gz_bytes))
        .ok_or_else(|| invalid("delta archive size overflow"))?;
    let delta_unpacked_total: u64 = missing_delta
        .iter()
        .try_fold(0_u64, |acc, (_, delta)| acc.checked_add(delta.bytes))
        .ok_or_else(|| invalid("delta unpacked size overflow"))?;
    let metadata_bundle = if !missing_metadata.is_empty() {
        descriptor_metadata_bundle
    } else {
        None
    };

    let (use_delta, need_binaries_bundle, need_metadata_bundle) = match binaries_bundle {
        Some(bins_bundle) => {
            let delta_combined_bytes = delta_gz_total
                .checked_add(metadata_bundle.map_or(0, |b| b.bytes))
                .ok_or_else(|| invalid("delta download size overflow"))?;
            let binaries_threshold = bins_bundle.bytes / 4 * 3;
            let use_delta = !missing_delta.is_empty()
                && missing_delta.len() <= DELTA_MAX_FILES
                && (missing_metadata.is_empty() || metadata_bundle.is_some())
                && delta_combined_bytes < binaries_threshold;
            let use_metadata_only = missing_delta.is_empty()
                && !missing_metadata.is_empty()
                && metadata_bundle.is_some();
            let need_binaries = (!missing_delta.is_empty() || !missing_metadata.is_empty())
                && !use_delta
                && !use_metadata_only;
            let need_metadata = (use_delta || use_metadata_only) && !missing_metadata.is_empty();
            (use_delta, need_binaries, need_metadata)
        }
        None => {
            if !missing_metadata.is_empty() && metadata_bundle.is_none() {
                return Err(invalid("missing metadata bundle descriptor"));
            }
            (
                !missing_delta.is_empty(),
                false,
                !missing_metadata.is_empty(),
            )
        }
    };

    // The legacy and new service names can point to the very same executable.
    // Count that payload only once when comparing patch and full-file costs.
    let aliases = if use_delta && binaries_bundle.is_none() {
        separate_aliases(&mut missing_delta)
    } else {
        Vec::new()
    };
    let panda_only = need_metadata_bundle
        && missing_metadata.iter().all(|a| {
            !a.executable
                && identity::PANDA_FIRMWARE_ASSETS
                    .iter()
                    .any(|p| a.path == Path::new(p))
        });
    let patch_plan = if (use_delta || panda_only) && binaries_bundle.is_none() {
        patches::plan(
            base,
            sha,
            staging,
            reuse_roots,
            &missing_delta,
            panda_only,
            compact_index,
            download,
        )
    } else {
        patches::Plan::default()
    };

    let delta_temp_peak = if use_delta {
        let mut sizes: Vec<u64> = missing_delta.iter().map(|(_, d)| d.gz_bytes).collect();
        sizes.sort_unstable_by(|a, b| b.cmp(a));
        sizes
            .into_iter()
            .take(DELTA_CONCURRENCY)
            .try_fold(0_u64, |acc, size| acc.checked_add(size))
            .ok_or_else(|| invalid("delta temp space overflow"))?
    } else {
        0
    };

    let max_temp_archive = [
        need_binaries_bundle.then(|| binaries_bundle.map_or(0, |b| b.bytes)),
        need_metadata_bundle.then(|| metadata_bundle.map_or(0, |b| b.bytes)),
        use_delta.then_some(delta_temp_peak),
    ]
    .into_iter()
    .flatten()
    .max()
    .unwrap_or(0);
    let unpack_growth = parts
        .iter()
        .try_fold(remaining, |n, part| n.checked_add(part.unpacked_bytes))
        .ok_or_else(|| invalid("companion space overflow"))?
        .checked_add(if need_binaries_bundle {
            binaries_bundle.map_or(0, |b| b.unpacked_bytes)
        } else {
            0
        })
        .and_then(|n| {
            n.checked_add(if need_metadata_bundle {
                metadata_bundle.map_or(0, |b| b.unpacked_bytes)
            } else {
                0
            })
        })
        .and_then(|n| n.checked_add(if use_delta { delta_unpacked_total } else { 0 }))
        .ok_or_else(|| invalid("incremental unpack size overflow"))?;
    let source_growth = unpacked_bytes.min(128 * 1024 * 1024);
    let growth = max_temp_archive
        .checked_add(unpack_growth)
        .and_then(|n| n.checked_add(source_growth))
        .and_then(|n| n.checked_add(patch_plan.bytes()))
        .ok_or_else(|| invalid("incremental space requirement overflow"))?;
    ensure_space(root, reserve_bytes, growth)?;

    let dl_dir = tempfile::Builder::new()
        .prefix(".pending-")
        .tempdir_in(staging)?;
    let mut downloaded_bytes = info_bytes + patch_plan.index_bytes;
    let mut downloaded_assets = 1 + usize::from(patch_plan.index_bytes != 0);

    let download_bundle = |bundle: &BundleArchive,
                           destination: &Path,
                           downloaded_bytes: &mut u64,
                           downloaded_assets: &mut usize|
     -> Result<()> {
        let dl_file = dl_dir.path().join(format!("{}.part", bundle.name));
        download.download(&bundle.url(), &dl_file, bundle.bytes)?;
        if fs::metadata(&dl_file)?.len() != bundle.bytes
            || identity::digest(&dl_file)? != bundle.sha256
        {
            return Err(invalid(format!(
                "bundle bytes or SHA-256 mismatch: {}",
                bundle.name
            )));
        }
        web_transfer::applying();
        archive::extract_bundle(&dl_file, destination, bundle.unpacked_bytes, true)?;
        fs::remove_file(&dl_file)?;
        *downloaded_bytes = downloaded_bytes.saturating_add(bundle.bytes);
        *downloaded_assets += 1;
        Ok(())
    };

    for (i, part) in parts.iter().enumerate() {
        transport::report(&format!("Assets {}/{}", i + 1, parts.len()));
        let before = companions::cached_bytes(&cache, part);
        let file = companions::fetch(&cache, part, download)?;
        web_transfer::applying();
        archive::extract_bundle(&file, staging, part.unpacked_bytes, true)?;
        downloaded_bytes = downloaded_bytes.saturating_add(part.bytes.saturating_sub(before));
        downloaded_assets += usize::from(before < part.bytes);
    }
    transport::report("Installing runtime...");
    if need_binaries_bundle {
        let bundle =
            binaries_bundle.ok_or_else(|| invalid("missing binaries bundle descriptor"))?;
        download_bundle(
            bundle,
            staging,
            &mut downloaded_bytes,
            &mut downloaded_assets,
        )?;
    } else {
        if use_delta {
            let patched = patches::apply(
                &patch_plan,
                base,
                dl_dir.path(),
                staging,
                &missing_delta,
                download,
                &mut downloaded_bytes,
                &mut downloaded_assets,
            )?;
            missing_delta.retain(|(artifact, _)| !patched.contains(&artifact.path));
            download_deltas(
                &missing_delta,
                base,
                dl_dir.path(),
                staging,
                download,
                &mut downloaded_bytes,
                &mut downloaded_assets,
            )?;
            for (source, alias) in aliases {
                install_alias(staging, source, alias)?;
            }
        }
        if need_metadata_bundle {
            let bundle =
                metadata_bundle.ok_or_else(|| invalid("missing metadata bundle descriptor"))?;
            let mut installed = false;
            if let Some(panda) = patch_plan
                .panda
                .filter(|p| p.bytes < bundle.bytes && p.unpacked_bytes <= bundle.unpacked_bytes)
            {
                // Never extract optional patch contents over verified runtime files.
                let isolated = tempfile::tempdir_in(dl_dir.path())?;
                let result = download_bundle(
                    &panda,
                    isolated.path(),
                    &mut downloaded_bytes,
                    &mut downloaded_assets,
                )
                .and_then(|()| install_panda(isolated.path(), staging, &missing_metadata));
                match result {
                    Ok(()) => installed = true,
                    Err(error) => println!("Panda patch rejected, using full metadata: {error}"),
                }
            }
            if !installed {
                download_bundle(
                    bundle,
                    staging,
                    &mut downloaded_bytes,
                    &mut downloaded_assets,
                )?;
            }
        }
    }
    println!(
        "Runtime incremental update: reused {}/{} files locally; downloaded {} bytes across {} asset(s)",
        placed.len(),
        manifest.files.len(),
        downloaded_bytes,
        downloaded_assets
    );
    Ok(())
}

fn install_panda(source: &Path, staging: &Path, missing: &[&Artifact]) -> Result<()> {
    // Check the entire subset against the target manifest before placing any
    // file. The optional patch index is not an authority for firmware identity.
    for artifact in missing {
        let file = source.join(&artifact.path);
        let meta = fs::symlink_metadata(&file)?;
        if !meta.is_file()
            || meta.permissions().mode() & 0o777 != 0o644
            || identity::digest(&file)? != artifact.sha256
        {
            return Err(invalid("Panda file does not match manifest"));
        }
    }
    archive::real_directory(staging, Path::new("panda/board/obj"))?;
    for artifact in missing {
        fs::hard_link(source.join(&artifact.path), staging.join(&artifact.path))?;
    }
    Ok(())
}

fn separate_aliases<'a>(
    missing: &mut Vec<(&'a Artifact, &'a DeltaAssetV3)>,
) -> Vec<(&'a Artifact, &'a Artifact)> {
    let mut primary = BTreeMap::new();
    let mut aliases = Vec::new();
    missing.retain(|&(artifact, delta)| {
        let key = (
            &delta.sha256,
            delta.bytes,
            delta.executable,
            &delta.gz_sha256,
            delta.gz_bytes,
        );
        match primary.entry(key) {
            std::collections::btree_map::Entry::Vacant(entry) => {
                entry.insert(artifact);
                true
            }
            std::collections::btree_map::Entry::Occupied(entry) => {
                aliases.push((*entry.get(), artifact));
                false
            }
        }
    });
    aliases
}

fn install_alias(staging: &Path, source: &Artifact, alias: &Artifact) -> Result<()> {
    let parent = alias
        .path
        .parent()
        .ok_or_else(|| invalid("alias has no parent"))?;
    archive::real_directory(staging, parent)?;
    let file = staging.join(&source.path);
    let target = staging.join(&alias.path);
    if fs::hard_link(&file, &target).is_err() {
        let mut input = File::open(&file)?;
        let size = input.metadata()?.len();
        archive::write_verified(&mut input, &target, size, &alias.sha256, alias.executable)?;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn download_one_delta(
    idx: usize,
    artifact: &Artifact,
    delta: &DeltaAssetV3,
    base: &str,
    dl_dir: &Path,
    staging: &Path,
    download: &impl Download,
    cancel: &AtomicBool,
) -> Result<()> {
    let dl_file = dl_dir.join(format!("delta-{idx}.gz.part"));
    let url = delta.url(base);
    let before = fs::symlink_metadata(&dl_file).map_or(0, |m| if m.is_file() { m.len() } else { 0 });
    for attempt in 0..2 {
        if cancel.load(Ordering::Relaxed) {
            return Err(invalid("runtime download cancelled"));
        }
        download.download_cancellable(&url, &dl_file, delta.gz_bytes, cancel)?;
        if fs::metadata(&dl_file)?.len() == delta.gz_bytes
            && identity::digest(&dl_file)? == delta.gz_sha256
        {
            let result = archive::extract_gzip_file(
                &dl_file,
                &staging.join(&artifact.path),
                delta.bytes,
                &delta.sha256,
                delta.executable,
            );
            let _ = fs::remove_file(&dl_file);
            return result;
        }
        let _ = fs::remove_file(&dl_file);
        if before == 0 || attempt > 0 {
            break;
        }
    }
    Err(invalid(format!(
        "delta asset bytes or SHA-256 mismatch: {}",
        delta.asset
    )))
}

fn download_deltas(
    missing_delta: &[(&Artifact, &DeltaAssetV3)],
    base: &str,
    dl_dir: &Path,
    staging: &Path,
    download: &impl Download,
    downloaded_bytes: &mut u64,
    downloaded_assets: &mut usize,
) -> Result<()> {
    // Pre-create parent directories sequentially so parallel extractors only write distinct files.
    for (artifact, _) in missing_delta {
        let parent = artifact
            .path
            .parent()
            .ok_or_else(|| invalid("delta artifact has no parent"))?;
        archive::real_directory(staging, parent)?;
    }

    let workers = DELTA_CONCURRENCY.min(missing_delta.len());
    if workers <= 1 {
        let cancel = AtomicBool::new(false);
        for (idx, (artifact, delta)) in missing_delta.iter().enumerate() {
            download_one_delta(idx, artifact, delta, base, dl_dir, staging, download, &cancel)?;
            *downloaded_bytes = downloaded_bytes.saturating_add(delta.gz_bytes);
            *downloaded_assets += 1;
        }
        return Ok(());
    }

    let next_idx = AtomicUsize::new(0);
    let failed = AtomicBool::new(false);
    let first_error: Mutex<Option<Error>> = Mutex::new(None);
    std::thread::scope(|scope| {
        for _ in 0..workers {
            scope.spawn(|| loop {
                if failed.load(Ordering::Relaxed) {
                    break;
                }
                let idx = next_idx.fetch_add(1, Ordering::Relaxed);
                let Some(&(artifact, delta)) = missing_delta.get(idx) else {
                    break;
                };
                if let Err(err) = download_one_delta(
                    idx, artifact, delta, base, dl_dir, staging, download, &failed,
                ) {
                    failed.store(true, Ordering::Relaxed);
                    let mut slot = first_error.lock().unwrap_or_else(|e| e.into_inner());
                    if slot.is_none() {
                        *slot = Some(err);
                    }
                    break;
                }
            });
        }
    });
    if let Some(err) = first_error.into_inner().unwrap_or_else(|e| e.into_inner()) {
        return Err(err);
    }
    for (_, delta) in missing_delta {
        *downloaded_bytes = downloaded_bytes.saturating_add(delta.gz_bytes);
        *downloaded_assets += 1;
    }
    Ok(())
}

fn reuse_matching_files(
    staging: &Path,
    manifest: &Manifest,
    reuse_roots: &[PathBuf],
    delta_files: &BTreeMap<PathBuf, DeltaAssetV3>,
) -> Result<BTreeSet<PathBuf>> {
    let mut roots = Vec::new();
    for candidate in reuse_roots {
        if let Ok(canon) = candidate.canonicalize() {
            if canon.is_dir() && !roots.contains(&canon) {
                roots.push(canon);
            }
        }
    }
    let mut placed = BTreeSet::new();
    if roots.is_empty() {
        return Ok(placed);
    }

    use std::os::unix::fs::MetadataExt;
    let mut shared = BTreeMap::new();
    // Pass 1: reuse verified regular files (preferring same-filesystem hard links).
    for artifact in &manifest.files {
        let expected_size = delta_files.get(&artifact.path).map(|d| d.bytes);
        let candidates = roots
            .iter()
            .map(|root| (root, root.join(&artifact.path), false));
        // The packer copies tracked DBCs to the radar overlay. Try the target
        // checkout (appended last) before requesting the full metadata archive.
        let tracked = roots.last().and_then(|root| {
            let path = &artifact.path;
            if !artifact.executable
                && path.parent() == Some(Path::new("rust/bin/radarcan-dbc"))
                && path.extension().is_some_and(|ext| ext == "dbc")
            {
                Some((
                    root,
                    root.join("opendbc_repo/opendbc/dbc")
                        .join(path.file_name()?),
                    true,
                ))
            } else {
                None
            }
        });
        for (reuse_root, src, from_checkout) in candidates.chain(tracked) {
            let Ok(meta) = fs::symlink_metadata(&src) else {
                continue;
            };
            if !meta.is_file() || meta.permissions().mode() & 0o6000 != 0 {
                continue;
            }
            if let Some(expected_size) = expected_size {
                if meta.len() != expected_size {
                    continue;
                }
            }
            let Some(src_parent_canon) = src.parent().and_then(|p| p.canonicalize().ok()) else {
                continue;
            };
            if !src_parent_canon.starts_with(reuse_root) {
                continue;
            }
            if identity::digest(&src).ok().as_deref() != Some(artifact.sha256.as_str()) {
                continue;
            }
            if identity::verify_elf(&src, artifact.executable).is_err() {
                continue;
            }
            let parent = artifact
                .path
                .parent()
                .ok_or_else(|| invalid("artifact has no parent"))?;
            archive::real_directory(staging, parent)?;
            let dst = staging.join(&artifact.path);
            let mode_matches = (meta.permissions().mode() & 0o111 != 0) == artifact.executable;
            // Link identical immutable runtime payloads to one inode in the
            // new generation. Linux can then share their page cache even
            // though every path is independently hashed again on each boot.
            let key = (
                &artifact.sha256,
                meta.len(),
                meta.mode(),
                meta.uid(),
                meta.gid(),
            );
            let share =
                mode_matches && meta.len() >= 1024 * 1024 && artifact.path.starts_with("rust/bin");
            let source = if share {
                shared.get(&key).unwrap_or(&src)
            } else {
                &src
            };
            // A later Git edit must never modify the runtime DBC through a hard link.
            if from_checkout || !mode_matches || fs::hard_link(source, &dst).is_err() {
                copy_bounded(&src, &dst, meta.len())?;
                fs::set_permissions(
                    &dst,
                    fs::Permissions::from_mode(if artifact.executable { 0o755 } else { 0o644 }),
                )?;
            } else if share {
                shared.entry(key).or_insert(dst);
            }
            placed.insert(artifact.path.clone());
            break;
        }
    }

    // Pass 2: reuse sibling symlinks inside rust/bin whose target is already placed.
    for artifact in &manifest.files {
        if placed.contains(&artifact.path) || !artifact.path.starts_with("rust/bin") {
            continue;
        }
        let Some(parent) = artifact.path.parent() else {
            continue;
        };
        for reuse_root in &roots {
            let src = reuse_root.join(&artifact.path);
            let Ok(meta) = fs::symlink_metadata(&src) else {
                continue;
            };
            if !meta.file_type().is_symlink() {
                continue;
            }
            let Ok(target) = fs::read_link(&src) else {
                continue;
            };
            let mut comps = target.components();
            let Some(Component::Normal(file_name)) = comps.next() else {
                continue;
            };
            if comps.next().is_some() {
                continue;
            }
            let sibling_rel = parent.join(file_name);
            if !placed.contains(&sibling_rel) {
                continue;
            }
            let staged_target = staging.join(&sibling_rel);
            if identity::digest(&staged_target).ok().as_deref() != Some(artifact.sha256.as_str()) {
                continue;
            }
            archive::real_directory(staging, parent)?;
            symlink(&target, staging.join(&artifact.path))?;
            placed.insert(artifact.path.clone());
            break;
        }
    }

    Ok(placed)
}

/// Only reuse a complete, regular, exact-source archive; active executables may
/// be damaged, which is precisely why repair must not depend on their hashes.
pub(crate) fn repair_package(root: &Path, sha: &str) -> Option<(PathBuf, PathBuf)> {
    let read = || -> Result<(PathBuf, PathBuf)> {
        let generation = activation::active_generation(root)?;
        let descriptor_path = generation.join(".runtime-release.json");
        let archive_path = generation.join(CACHED_ARCHIVE);
        if !fs::symlink_metadata(&descriptor_path)?.is_file()
            || !fs::symlink_metadata(&archive_path)?.is_file()
        {
            return Err(invalid("offline repair cache must contain regular files"));
        }
        let descriptor: Descriptor = identity::read_json(&descriptor_path)?;
        descriptor.validate(sha)?;
        let Descriptor::V1(v1) = descriptor else {
            return Err(invalid("incremental runtime uses local reuse for repair"));
        };
        let expected_prefix = format!("gen-{sha}-{}-", v1.archive.sha256);
        if !generation
            .file_name()
            .and_then(|s| s.to_str())
            .is_some_and(|s| s.starts_with(&expected_prefix))
            || fs::metadata(&archive_path)?.len() != v1.archive.bytes
            || identity::digest(&archive_path)? != v1.archive.sha256
        {
            return Err(invalid("offline repair cache identity or digest mismatch"));
        }
        Ok((archive_path, descriptor_path))
    };
    match read() {
        Ok(package) => Some(package),
        Err(Error::Io(error)) if error.kind() == std::io::ErrorKind::NotFound => None,
        Err(error) => {
            eprintln!("Local repair package unavailable: {error}");
            None
        }
    }
}

pub(crate) fn checkout_sha(root: &Path) -> Result<String> {
    let output = Command::new("git")
        .args(["rev-parse", "--verify", "HEAD"])
        .current_dir(root)
        .output()?;
    let sha = String::from_utf8(output.stdout)
        .map_err(|_| invalid("git returned non-UTF8 SHA"))?
        .trim()
        .to_owned();
    if !output.status.success() || !identity::hex(&sha, 40) {
        return Err(invalid("checkout has no valid full source SHA"));
    }
    Ok(sha)
}

fn check_installed(root: &Path, sha: &str) -> Result<()> {
    check_installed_with(root, sha, 1)
}

/// `readers` above one only for the launcher's boot-time activation check.
fn check_installed_with(root: &Path, sha: &str, readers: usize) -> Result<()> {
    if fs::symlink_metadata(root.join("rust/.runtime-active")).is_ok() {
        let generation = activation::active_generation(root)?;
        let descriptor: Descriptor =
            identity::read_json(&generation.join(".runtime-release.json"))?;
        descriptor.validate(sha)?;
        let manifest = identity::verify_generation_with(&generation, &descriptor, readers)?;
        for (path, expected) in [
            ("rust/bin", generation.join("rust/bin")),
            (
                "rust/runtime-manifest.json",
                generation.join("rust/runtime-manifest.json"),
            ),
        ] {
            if root.join(path).canonicalize()? != expected.canonicalize()? {
                return Err(invalid("runtime paths do not refer to active generation"));
            }
        }
        identity::verify_source_assets_with(root, &manifest, readers)?;
        return Ok(());
    }
    let manifest: Manifest = identity::read_json(&root.join("rust/runtime-manifest.json"))?;
    manifest.validate(sha)?;
    identity::verify_files_with(root, &manifest, readers)
}

fn ensure_space(root: &Path, reserve: u64, growth: u64) -> Result<()> {
    let stat = rustix::fs::statvfs(root).map_err(std::io::Error::from)?;
    let available = stat
        .f_bavail
        .checked_mul(stat.f_frsize)
        .ok_or_else(|| invalid("available space overflow"))?;
    let needed = reserve
        .checked_add(growth)
        .ok_or_else(|| invalid("required space overflow"))?;
    if available < needed {
        return Err(invalid(format!("insufficient disk space: {available} available, {needed} required; user data was not removed")));
    }
    Ok(())
}

pub(crate) fn copy_bounded(source: &Path, dest: &Path, max: u64) -> Result<()> {
    use std::io::Read;
    let mut input =
        File::open(source)?.take(max.checked_add(1).ok_or_else(|| invalid("size overflow"))?);
    let mut output = File::create(dest)?;
    if std::io::copy(&mut input, &mut output)? > max {
        return Err(invalid("input exceeds declared size limit"));
    }
    output.sync_all()?;
    Ok(())
}

#[cfg(test)]
mod reuse_tests {
    use super::*;
    use std::os::unix::fs::MetadataExt;

    #[test]
    fn incremental_reuse_shares_only_verified_matching_runtime_files() {
        let old = tempfile::tempdir().unwrap();
        let stage = tempfile::tempdir().unwrap();
        let payload = vec![7; 1024 * 1024];
        let mut manifest = Manifest {
            schema: 1,
            source_commit: "a".repeat(40),
            agnos_version: "20.8".into(),
            files: vec![],
        };
        for file in [
            "rust/bin/a",
            "rust/bin/sub/b",
            "rust/bin/private",
            "openpilot/selfdrive/assets/fonts/test.ttf",
            "rust/bin/bad",
        ] {
            let path = old.path().join(file);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(&path, &payload).unwrap();
            fs::set_permissions(
                &path,
                fs::Permissions::from_mode(if file.ends_with("private") {
                    0o600
                } else {
                    0o644
                }),
            )
            .unwrap();
            manifest.files.push(Artifact {
                path: file.into(),
                executable: false,
                sha256: identity::digest(&path).unwrap(),
            });
        }
        fs::write(old.path().join("rust/bin/bad"), vec![8; payload.len()]).unwrap();
        let placed = reuse_matching_files(
            stage.path(),
            &manifest,
            &[old.path().to_owned()],
            &BTreeMap::new(),
        )
        .unwrap();
        assert_eq!(placed.len(), 4);
        assert!(!stage.path().join("rust/bin/bad").exists());
        let ino = |root: &Path, file: &str| fs::metadata(root.join(file)).unwrap().ino();
        assert_ne!(
            ino(old.path(), "rust/bin/a"),
            ino(old.path(), "rust/bin/sub/b")
        );
        let shared = ino(stage.path(), "rust/bin/a");
        assert_eq!(shared, ino(stage.path(), "rust/bin/sub/b"));
        assert_ne!(shared, ino(stage.path(), "rust/bin/private"));
        assert_ne!(
            shared,
            ino(stage.path(), "openpilot/selfdrive/assets/fonts/test.ttf")
        );
    }
}
