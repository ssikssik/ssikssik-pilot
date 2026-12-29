//! Stage source and its matching native package together; switch only at startup.
#[path = "prebuilt_source.rs"]
mod prebuilt_source;

use crate::{activation::sync_directory, checkout_sha, identity, invalid, Options, Result};
use serde::{Deserialize, Serialize};
use std::{
    ffi::{CStr, OsString},
    fs::{self, File, OpenOptions},
    io::Write,
    os::{
        fd::{AsFd, BorrowedFd},
        unix::fs::MetadataExt,
    },
    path::{Path, PathBuf},
    process::Command,
    time::Instant,
};

const READY: &str = ".runtime-update-ready.json";
const JOURNAL: &str = ".runtime-update-journal.json";
const PENDING_PREFIX: &str = ".pending-update-";
const PENDING_NONCE_LENGTH: usize = 6;

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
struct Ready {
    schema: u32,
    previous_commit: String,
    target_commit: String,
    nonce: String,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    device_build: bool,
}
impl Ready {
    fn validate(&self) -> Result<()> {
        if self.schema != 1
            || !identity::hex(&self.previous_commit, 40)
            || !identity::hex(&self.target_commit, 40)
            || self.nonce.is_empty()
            || self.nonce.len() > 32
            || !self.nonce.bytes().all(|b| b.is_ascii_alphanumeric())
        {
            return Err(invalid("invalid native update identity"));
        }
        Ok(())
    }
    fn backup(&self, staging: &Path) -> PathBuf {
        staging.join(format!("old_openpilot.{}", self.nonce))
    }
}

pub struct StageOptions {
    root: PathBuf,
    source: Option<PathBuf>,
    target: String,
    staging: Option<PathBuf>,
    _params: Option<PathBuf>,
    branch: Option<String>,
    detach: bool,
    ff_only: bool,
    offline: Option<(PathBuf, PathBuf)>,
    reuse_roots: Vec<PathBuf>,
    reserve: u64,
    device_build: bool,
}
impl StageOptions {
    pub fn parse(mut args: impl Iterator<Item = OsString>) -> Result<Self> {
        let mut root = None;
        let mut source = None;
        let mut target = None;
        let mut staging = None;
        let mut params = None;
        let mut branch = None;
        let mut detach = false;
        let mut ff_only = false;
        let mut device_build = false;
        let mut archive = None;
        let mut descriptor = None;
        let mut reuse_roots = Vec::new();
        let mut reserve = super::DEFAULT_RESERVE;
        while let Some(arg) = args.next() {
            match arg.to_str() {
                Some("--root") if root.is_none() => root = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--source") if source.is_none() => source = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--target") if target.is_none() => target = Some(text(super::value(&mut args)?)?),
                Some("--staging") if staging.is_none() => staging = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--params-root") if params.is_none() => params = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--branch") if branch.is_none() => branch = Some(text(super::value(&mut args)?)?),
                Some("--detach") if !detach => detach = true,
                Some("--ff-only") if !ff_only => ff_only = true,
                Some("--device-build") if !device_build => device_build = true,
                Some("--archive") if archive.is_none() => archive = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--descriptor") if descriptor.is_none() => descriptor = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--reuse-from") => reuse_roots.push(PathBuf::from(super::value(&mut args)?)),
                Some("--reserve-bytes") => reserve = text(super::value(&mut args)?)?.parse().map_err(|_| invalid("invalid reserve"))?,
                _ => return Err(invalid("usage: openpilot-runtime-install --stage-update --root ROOT --target REV [--source CHECKOUT] [--staging PATH] [--params-root PATH] [--branch NAME | --detach] [--ff-only] [--device-build] [--archive PATH --descriptor PATH] [--reuse-from PATH]... [--reserve-bytes BYTES]")),
            }
        }
        if detach && branch.is_some() {
            return Err(invalid("--branch and --detach are mutually exclusive"));
        }
        let offline = match (archive, descriptor) {
            (Some(a), Some(d)) => Some((a, d)),
            (None, None) => None,
            _ => {
                return Err(invalid(
                    "--archive and --descriptor must be provided together",
                ))
            }
        };
        Ok(Self {
            root: root.ok_or_else(|| invalid("--root required"))?,
            source,
            target: target.ok_or_else(|| invalid("--target required"))?,
            staging,
            _params: params,
            branch,
            detach,
            ff_only,
            offline,
            reuse_roots,
            reserve,
            device_build,
        })
    }
}

fn text(value: OsString) -> Result<String> {
    value
        .into_string()
        .map_err(|_| invalid("non UTF8 update argument"))
}
fn git_command(root: &Path) -> Command {
    let mut command = Command::new("git");
    command
        .args([
            "-c",
            "core.hooksPath=/dev/null",
            "-c",
            "core.fsmonitor=false",
        ])
        .env("GIT_LFS_SKIP_SMUDGE", "1")
        .current_dir(root);
    command
}
fn output(command: &mut Command) -> Result<String> {
    let output = command.output()?;
    if !output.status.success() {
        return Err(invalid(format!(
            "native update Git command failed: {}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        )));
    }
    String::from_utf8(output.stdout).map_err(|_| invalid("Git returned non UTF8 output"))
}
fn git(root: &Path, args: &[&str]) -> Result<String> {
    output(git_command(root).args(args))
}
// Read user transport/tracking metadata without copying clone-specific core paths.
fn config_values(root: &Path, pattern: &str) -> Result<Vec<(String, String)>> {
    let output = git_command(root)
        .args(["config", "--local", "--null", "--get-regexp", pattern])
        .output()?;
    if output.status.code() == Some(1) {
        return Ok(Vec::new());
    }
    if !output.status.success() {
        return Err(invalid("cannot read configured update remotes"));
    }
    let text = String::from_utf8(output.stdout).map_err(|_| invalid("non UTF8 remote config"))?;
    text.split('\0')
        .filter(|entry| !entry.is_empty())
        .map(|entry| {
            let (key, value) = entry
                .split_once('\n')
                .ok_or_else(|| invalid("invalid remote config"))?;
            Ok((key.to_owned(), value.to_owned()))
        })
        .collect()
}
struct TransactionLock(File);

impl Drop for TransactionLock {
    fn drop(&mut self) {
        // Explicitly release the flock before closing so a sibling thread
        // currently between fork() and execve() cannot keep the lock alive
        // via an inherited O_CLOEXEC descriptor on the same open file description.
        let _ = self.0.unlock();
    }
}

fn acquire(staging: &Path) -> Result<TransactionLock> {
    let lock = OpenOptions::new()
        .create(true)
        .truncate(false)
        .read(true)
        .write(true)
        .open(staging.join(".runtime-update.lock"))?;
    lock.try_lock()
        .map_err(|e| invalid(format!("native update transaction is busy: {e}")))?;
    Ok(TransactionLock(lock))
}
fn pending_nonce(name: &str) -> Option<&str> {
    name.strip_prefix(PENDING_PREFIX).filter(|nonce| {
        nonce.len() == PENDING_NONCE_LENGTH && nonce.bytes().all(|b| b.is_ascii_alphanumeric())
    })
}
fn directory_identity(path: &Path) -> Result<(u64, u64)> {
    let metadata = fs::symlink_metadata(path)?;
    if !metadata.is_dir() {
        return Err(invalid(format!(
            "native checkout/staging must be a real directory: {}",
            path.display()
        )));
    }
    Ok((metadata.dev(), metadata.ino()))
}
fn unchanged_directory(path: &Path, expected: (u64, u64)) -> Result<()> {
    if directory_identity(path)? != expected {
        return Err(invalid(format!(
            "native update directory changed during verification: {}",
            path.display()
        )));
    }
    Ok(())
}

// A killed preparer cannot run TempDir::drop. The shared staging lock proves
// no cooperative preparer still owns these unpublished directories. Never follow
// a symlink, and leave ordinary files and complete rollback checkouts untouched.
fn clean_pending(staging: &Path) -> Result<()> {
    for entry in fs::read_dir(staging)? {
        let entry = entry?;
        if entry.file_name().to_str().and_then(pending_nonce).is_some()
            && entry.file_type()?.is_dir()
        {
            fs::remove_dir_all(entry.path())?;
        }
    }
    sync_directory(staging)
}

fn write_json(path: &Path, ready: &Ready) -> Result<()> {
    let parent = path
        .parent()
        .ok_or_else(|| invalid("update marker has no parent"))?;
    let mut file = tempfile::NamedTempFile::new_in(parent)?;
    file.write_all(&serde_json::to_vec(ready)?)?;
    file.as_file().sync_all()?;
    file.persist(path).map_err(|e| e.error)?;
    sync_directory(parent)
}
fn read_ready(root: &Path) -> Result<Ready> {
    let ready: Ready = identity::read_json(&root.join(READY))?;
    ready.validate()?;
    Ok(ready)
}
fn verify_git_checkout(root: &Path, ready: &Ready) -> Result<()> {
    directory_identity(root)?;
    ready.validate()?;
    if checkout_sha(root)? != ready.target_commit {
        return Err(invalid("staged source does not match the verified target"));
    }
    if !fs::symlink_metadata(root.join(".git"))?.is_dir()
        || root.join(".git/objects/info/alternates").exists()
    {
        return Err(invalid("staged checkout must have independent Git objects"));
    }
    let changes = git(root, &["diff", "--name-only", "-z", "HEAD", "--"])?;
    for path in changes.split('\0').filter(|path| !path.is_empty()) {
        if !identity::source_asset(Path::new(path)) {
            return Err(invalid(format!("staged tracked source changed: {path}")));
        }
    }
    Ok(())
}
const DEVICE_BUILD_PENDING: &str = "rust/.device-build-pending";
const DEVICE_BUILD_SCRIPT: &str = "rust/tools/ssikssik_device_build.sh";

fn verify_device_build_pending(root: &Path, ready: &Ready) -> Result<()> {
    let pending = fs::read_to_string(root.join(DEVICE_BUILD_PENDING))
        .map_err(|_| invalid("staged on-device build marker is missing"))?;
    if pending.trim() != ready.target_commit {
        return Err(invalid("staged on-device build marker does not match target"));
    }
    if !root.join(DEVICE_BUILD_SCRIPT).is_file() {
        return Err(invalid("staged on-device build script is missing"));
    }
    if !root.join("rust/bin/openpilot-launch").is_file() {
        return Err(invalid("staged on-device build bootstrap launcher is missing"));
    }
    for rel in identity::PANDA_FIRMWARE_ASSETS {
        let path = root.join(rel);
        let meta = fs::symlink_metadata(&path).map_err(|_| {
            invalid(format!(
                "staged on-device build is missing required Panda firmware: {rel}"
            ))
        })?;
        if !meta.is_file() || meta.len() == 0 {
            return Err(invalid(format!(
                "staged on-device build has invalid Panda firmware: {rel}"
            )));
        }
    }
    Ok(())
}
fn verify(root: &Path, ready: &Ready) -> Result<()> {
    verify_with(root, ready, 1)
}
fn verify_with(root: &Path, ready: &Ready, readers: usize) -> Result<()> {
    verify_git_checkout(root, ready)?;
    if ready.device_build {
        verify_device_build_pending(root, ready)
    } else {
        super::check_installed_with(root, &ready.target_commit, readers)
    }
}
fn hardlink_tree(src: &Path, dst: &Path) -> Result<()> {
    fs::create_dir_all(dst)?;
    for entry in fs::read_dir(src)? {
        let entry = entry?;
        let src_path = entry.path();
        let dst_path = dst.join(entry.file_name());
        let meta = fs::symlink_metadata(&src_path)?;
        if meta.is_dir() {
            hardlink_tree(&src_path, &dst_path)?;
        } else if meta.file_type().is_symlink() {
            let link_target = fs::read_link(&src_path)?;
            std::os::unix::fs::symlink(link_target, &dst_path)?;
        } else if meta.is_file() {
            link_or_copy(&src_path, &dst_path)?;
        }
    }
    Ok(())
}
fn stage_device_build_fallback(
    root: &Path,
    candidate: &Path,
    previous: &str,
    target: &str,
) -> Result<()> {
    if !candidate.join(DEVICE_BUILD_SCRIPT).is_file() {
        return Err(invalid(
            "target checkout lacks rust/tools/ssikssik_device_build.sh for on-device build",
        ));
    }
    // AGNOS devices do not carry arm-none-eabi-gcc to rebuild Panda firmware.
    // Refuse on-device fallback when Panda firmware or safety C sources changed
    // between the active checkout and target so we wait for the CI release.
    let firmware_diff = git(
        candidate,
        &[
            "diff",
            "--name-only",
            previous,
            target,
            "--",
            "panda/board",
            "opendbc_repo/opendbc/safety",
        ],
    )?;
    if !firmware_diff.trim().is_empty() {
        return Err(invalid(
            "target modifies Panda firmware sources; wait for CI runtime release",
        ));
    }
    let src_bin = root
        .join("rust/bin")
        .canonicalize()
        .map_err(|_| invalid("active runtime rust/bin missing for on-device build seed"))?;
    if !src_bin.join("openpilot-launch").is_file() {
        return Err(invalid(
            "active runtime lacks openpilot-launch for on-device build seed",
        ));
    }
    for rel in identity::PANDA_FIRMWARE_ASSETS {
        let src = root.join(rel);
        let meta = fs::symlink_metadata(&src).map_err(|_| {
            invalid(format!(
                "active runtime lacks required Panda firmware for on-device build seed: {rel}"
            ))
        })?;
        if !meta.is_file() || meta.len() == 0 {
            return Err(invalid(format!(
                "active runtime has invalid Panda firmware for on-device build seed: {rel}"
            )));
        }
    }
    for leftover in [
        "rust/.runtime-packages",
        "rust/.runtime-active",
        "rust/runtime-manifest.json",
        "rust/.runtime-install-rollback",
        "rust/.runtime-install-journal.json",
        "rust/bin",
    ] {
        let path = candidate.join(leftover);
        if let Ok(meta) = fs::symlink_metadata(&path) {
            if meta.is_dir() {
                fs::remove_dir_all(&path)?;
            } else {
                fs::remove_file(&path)?;
            }
        }
    }
    hardlink_tree(&src_bin, &candidate.join("rust/bin"))?;
    for rel in identity::PANDA_FIRMWARE_ASSETS {
        let src = root.join(rel);
        let dst = candidate.join(rel);
        if let Some(parent) = dst.parent() {
            fs::create_dir_all(parent)?;
        }
        if fs::symlink_metadata(&dst).is_ok() {
            fs::remove_file(&dst)?;
        }
        link_or_copy(&src, &dst)?;
    }
    sync_directory(&candidate.join("panda/board/obj"))?;
    let mut pending = File::create(candidate.join(DEVICE_BUILD_PENDING))?;
    writeln!(pending, "{target}")?;
    pending.sync_all()?;
    Ok(())
}
fn tree_bytes(root: &Path) -> Result<u64> {
    let mut bytes = 0_u64;
    let mut pending = vec![root.to_path_buf()];
    while let Some(path) = pending.pop() {
        let metadata = fs::symlink_metadata(&path)?;
        if metadata.is_dir() {
            for entry in fs::read_dir(&path)? {
                pending.push(entry?.path());
            }
        } else {
            bytes = bytes
                .checked_add(metadata.len())
                .ok_or_else(|| invalid("source size overflow"))?;
        }
    }
    Ok(bytes)
}
fn sync_tree(root: &Path) -> Result<()> {
    crate::activation::sync_tree(root)
}
fn link_or_copy(src: &Path, dst: &Path) -> Result<()> {
    if fs::hard_link(src, dst).is_ok() {
        return Ok(());
    }
    fs::copy(src, dst)?;
    Ok(())
}
fn object_exists(repo: &Path, sha: &str) -> bool {
    git_command(repo)
        .args(["cat-file", "-e", &format!("{sha}^{{object}}")])
        .output()
        .is_ok_and(|out| out.status.success())
}
fn existing_objects(repo: &Path, shas: &[&str]) -> Result<std::collections::HashSet<String>> {
    use std::process::Stdio;
    let mut existing = std::collections::HashSet::new();
    if shas.is_empty() {
        return Ok(existing);
    }
    let mut child = git_command(repo)
        .args(["cat-file", "--batch-check"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()?;
    if let Some(mut stdin) = child.stdin.take() {
        for sha in shas {
            writeln!(stdin, "{sha}")?;
        }
    }
    let out = child.wait_with_output()?;
    if !out.status.success() {
        return Err(invalid(format!(
            "native update Git command failed: {}",
            String::from_utf8_lossy(&out.stderr).trim()
        )));
    }
    for line in String::from_utf8_lossy(&out.stdout).lines() {
        let mut parts = line.split_whitespace();
        if let (Some(sha), Some(kind)) = (parts.next(), parts.next()) {
            if kind != "missing" {
                existing.insert(sha.to_owned());
            }
        }
    }
    Ok(existing)
}
fn fast_clone_local_objects(common: &Path, candidate: &Path, target: &str) -> Result<()> {
    let src_objects = common.join("objects");
    if common.join("objects/info/alternates").exists() || !src_objects.is_dir() {
        return Err(invalid("source uses alternates or lacks standard object store"));
    }
    fs::create_dir(candidate)?;
    output(git_command(candidate).args(["init", "--quiet"]))?;
    let dst_git = candidate.join(".git");
    let dst_objects = dst_git.join("objects");
    for entry in fs::read_dir(&src_objects)? {
        let entry = entry?;
        let name = entry.file_name();
        let Some(name_str) = name.to_str() else {
            continue;
        };
        if !entry.file_type()?.is_dir() {
            continue;
        }
        if name_str == "pack" {
            let dst_pack = dst_objects.join("pack");
            fs::create_dir_all(&dst_pack)?;
            for pack_entry in fs::read_dir(entry.path())? {
                let pack_entry = pack_entry?;
                if !pack_entry.file_type()?.is_file() {
                    continue;
                }
                let pname = pack_entry.file_name();
                // A filtered fetch keeps historical blobs at the remote. Copy
                // its sidecar independently, but still hard-link immutable packs.
                // The selected source tree is already complete at this point.
                if pname.to_str().is_some_and(|s| {
                    s.strip_prefix("pack-")
                        .and_then(|name| name.strip_suffix(".promisor"))
                        .is_some_and(|sha| identity::hex(sha, 40))
                }) {
                    fs::copy(pack_entry.path(), dst_pack.join(&pname))?;
                    continue;
                }
                let keep = pname.to_str().is_some_and(|s| {
                    s.starts_with("pack-")
                        && (s.ends_with(".pack")
                            || s.ends_with(".idx")
                            || s.ends_with(".rev")
                            || s.ends_with(".bitmap")
                            || s.ends_with(".keep"))
                });
                if keep {
                    link_or_copy(&pack_entry.path(), &dst_pack.join(&pname))?;
                }
            }
        } else if identity::hex(name_str, 2) {
            let dst_fanout = dst_objects.join(name_str);
            let mut created = false;
            for obj_entry in fs::read_dir(entry.path())? {
                let obj_entry = obj_entry?;
                if !obj_entry.file_type()?.is_file() {
                    continue;
                }
                let oname = obj_entry.file_name();
                if oname.to_str().is_some_and(|s| identity::hex(s, 38)) {
                    if !created {
                        fs::create_dir_all(&dst_fanout)?;
                        created = true;
                    }
                    link_or_copy(&obj_entry.path(), &dst_fanout.join(&oname))?;
                }
            }
        }
    }
    let shallow = common.join("shallow");
    if fs::symlink_metadata(&shallow).is_ok_and(|m| m.is_file()) {
        fs::copy(&shallow, dst_git.join("shallow"))?;
    }
    let grafts = common.join("info/grafts");
    if fs::symlink_metadata(&grafts).is_ok_and(|m| m.is_file()) {
        fs::create_dir_all(dst_git.join("info"))?;
        fs::copy(&grafts, dst_git.join("info/grafts"))?;
    }
    git(candidate, &["cat-file", "-e", &format!("{target}^{{commit}}")])?;
    Ok(())
}
fn clone_local_checkout(source: &Path, common: &Path, candidate: &Path, target: &str) -> Result<()> {
    if fast_clone_local_objects(common, candidate, target).is_ok() {
        return Ok(());
    }
    if candidate.exists() {
        let _ = fs::remove_dir_all(candidate);
    }
    output(
        git_command(source)
            .args([
                "clone",
                "--no-hardlinks",
                "--no-checkout",
                "--dissociate",
                "--",
            ])
            .arg(source)
            .arg(candidate),
    )?;
    // A local clone invents origin refs from local heads. They are not the
    // upstream branch inventory used by maintenance/UI, so replace that namespace
    // with the source's actual fetched remote refs before selecting a branch.
    git(candidate, &["remote", "remove", "origin"])?;
    if !object_exists(candidate, target) {
        output(
            git_command(candidate)
                .args(["fetch", "--no-tags", "--"])
                .arg(source)
                .arg(target),
        )?;
    }
    git(candidate, &["cat-file", "-e", &format!("{target}^{{commit}}")])?;
    Ok(())
}

fn read_proc_ppid(status_path: &Path) -> Option<u32> {
    let text = fs::read_to_string(status_path).ok()?;
    for line in text.lines() {
        if let Some(rest) = line.strip_prefix("PPid:") {
            return rest.trim().parse::<u32>().ok();
        }
    }
    None
}

fn cmdline_path_under_root(root: &Path, cmdline: &[u8]) -> Option<PathBuf> {
    use std::os::unix::ffi::OsStrExt;
    for arg in cmdline.split(|&b| b == 0).filter(|arg| !arg.is_empty()) {
        let rhs = arg.iter().position(|&b| b == b'=').map(|i| &arg[i + 1..]);
        for candidate in [Some(arg), rhs].into_iter().flatten() {
            if candidate.is_empty() {
                continue;
            }
            let path = Path::new(std::ffi::OsStr::from_bytes(candidate));
            if path.starts_with(root) {
                return Some(path.to_path_buf());
            }
        }
    }
    None
}

// Source exchange moves the old executable store to a rollback path. Its live
// daemons would no longer be provably same-store owners to the new bootstrap.
// Refuse that exchange; only this boot-locked launcher (and, while applying an
// update, its own short-lived openpilot-spinner child reaped before handoff)
// may cross it.
fn require_fresh_start(root: &Path, exempt_spinner_pid: Option<u32>) -> Result<()> {
    require_fresh_start_with(
        root,
        exempt_spinner_pid,
        Path::new("/proc"),
        rustix::process::geteuid().as_raw(),
        |pid_dir| fs::read_link(pid_dir.join("exe")),
        |pid_dir| fs::metadata(pid_dir).map(|metadata| metadata.uid()),
    )
}

fn require_fresh_start_with(
    root: &Path,
    exempt_spinner_pid: Option<u32>,
    proc_root: &Path,
    current_uid: u32,
    read_exe: impl Fn(&Path) -> std::io::Result<PathBuf>,
    entry_uid: impl Fn(&Path) -> std::io::Result<u32>,
) -> Result<()> {
    let root = root.canonicalize()?;
    let self_pid = std::process::id();
    let mut inaccessible = false;
    for entry in fs::read_dir(proc_root)? {
        let entry = entry?;
        let Some(pid) = entry
            .file_name()
            .to_str()
            .and_then(|name| name.parse::<u32>().ok())
        else {
            continue;
        };
        let pid_dir = entry.path();
        let executable = match read_exe(&pid_dir) {
            Ok(path) => path,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => continue,
            Err(error) if error.kind() == std::io::ErrorKind::PermissionDenied => {
                match entry_uid(&pid_dir) {
                    Ok(uid) if uid != current_uid => {
                        if let Ok(cmdline) = fs::read(pid_dir.join("cmdline")) {
                            if let Some(path) = cmdline_path_under_root(&root, &cmdline) {
                                return Err(invalid(format!(
                                    "live old runtime owner {pid} at {} prevents source exchange; reboot required",
                                    path.display()
                                )));
                            }
                        }
                        continue;
                    }
                    Err(meta_err) if meta_err.kind() == std::io::ErrorKind::NotFound => continue,
                    _ => {
                        inaccessible = true;
                        continue;
                    }
                }
            }
            Err(error) => return Err(error.into()),
        };
        let raw = executable.as_os_str().as_encoded_bytes();
        let raw = raw.strip_suffix(b" (deleted)").unwrap_or(raw);
        let executable =
            Path::new(<std::ffi::OsStr as std::os::unix::ffi::OsStrExt>::from_bytes(raw));
        if !executable.starts_with(&root) {
            continue;
        }
        if pid == self_pid
            && executable
                .file_name()
                .is_some_and(|name| name == "openpilot-launch")
        {
            continue;
        }
        if exempt_spinner_pid == Some(pid)
            && executable
                .file_name()
                .is_some_and(|name| name == "openpilot-spinner")
            && read_proc_ppid(&pid_dir.join("status")) == Some(self_pid)
        {
            continue;
        }
        return Err(invalid(format!(
            "live old runtime owner {pid} at {} prevents source exchange; reboot required",
            executable.display()
        )));
    }
    // Ordinary /proc access cannot establish the executable identity of another
    // security domain. Do not strand every startup on an unrelated OS process;
    // production activation remains a normal reboot, with the boot lock held.
    if inaccessible {
        eprintln!("native activation inventory could not inspect some OS processes; normal reboot boundary remains required");
    }
    Ok(())
}

fn resolve_staging_from(
    explicit: Option<PathBuf>,
    staging_env: Option<OsString>,
    updater_staging_env: Option<OsString>,
    root: &Path,
) -> PathBuf {
    explicit
        .or_else(|| staging_env.filter(|v| !v.is_empty()).map(PathBuf::from))
        .or_else(|| {
            updater_staging_env
                .filter(|v| !v.is_empty())
                .map(PathBuf::from)
        })
        .unwrap_or_else(|| {
            root.parent()
                .unwrap_or(Path::new("/data"))
                .join("safe_staging")
        })
}

fn resolve_staging(explicit: Option<PathBuf>, root: &Path) -> PathBuf {
    resolve_staging_from(
        explicit,
        std::env::var_os("STAGING_ROOT"),
        std::env::var_os("UPDATER_STAGING_ROOT"),
        root,
    )
}

fn ensure_overlay_consistent(dir: &Path) -> Result<()> {
    let flag = dir.join(".overlay_consistent");
    match fs::symlink_metadata(&flag) {
        Ok(metadata) if metadata.is_file() => return Ok(()),
        Ok(_) => return Err(invalid("overlay consistent flag is not a regular file")),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        Err(error) => return Err(error.into()),
    }
    File::create(&flag)?.sync_all()?;
    sync_directory(dir)
}

fn ensure_ready_excluded(checkout: &Path) -> Result<()> {
    let info = crate::archive::real_directory(checkout, Path::new(".git/info"))?;
    let path = info.join("exclude");
    let entry = format!("/{READY}");
    let existing = match fs::symlink_metadata(&path) {
        Ok(metadata) if metadata.is_file() => fs::read_to_string(&path)?,
        Ok(_) => return Err(invalid("git exclude path is not a regular file")),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => String::new(),
        Err(error) => return Err(error.into()),
    };
    if existing
        .lines()
        .any(|line| line.trim_end_matches('\r') == entry)
    {
        return Ok(());
    }
    let mut exclude = OpenOptions::new().create(true).append(true).open(&path)?;
    if !existing.is_empty() && !existing.ends_with('\n') {
        writeln!(exclude)?;
    }
    writeln!(exclude, "{entry}")?;
    exclude.sync_all()?;
    Ok(())
}

// ls-tree -l may lazily download every missing object, including the two
// Python-only inputs. Ask for sizes only for files going into the checkout.
// A temporary list avoids a pipe deadlock for large trees and preserves
// duplicate objects (each path still consumes space in the worktree).
fn selected_source_bytes(
    source: &Path,
    target: &str,
    excluded: &[String],
    staging: &Path,
) -> Result<u64> {
    use std::io::Seek;
    let tree = git(source, &["ls-tree", "-r", target])?;
    let mut list = tempfile::tempfile_in(staging)?;
    let mut count = 0;
    {
        let mut writer = std::io::BufWriter::new(&mut list);
        for line in tree.lines() {
            let (row, path) = line
                .split_once('\t')
                .ok_or_else(|| invalid("invalid source tree"))?;
            if row.starts_with("160000 commit ") || excluded.iter().any(|name| name == path) {
                continue;
            }
            let oid = row
                .split_whitespace()
                .nth(2)
                .filter(|s| identity::hex(s, 40))
                .ok_or_else(|| invalid("invalid source object"))?;
            writeln!(writer, "{oid}")?;
            count += 1;
        }
        writer.flush()?;
    }
    list.rewind()?;
    let sizes = output(
        git_command(source)
            .args(["cat-file", "--batch-check=%(objectsize)", "--buffer"])
            .stdin(list),
    )?;
    if sizes.lines().count() != count {
        return Err(invalid("incomplete source size inventory"));
    }
    sizes.lines().try_fold(0_u64, |total, row| {
        let size = row
            .parse::<u64>()
            .map_err(|_| invalid("missing required source object"))?;
        total
            .checked_add(size)
            .ok_or_else(|| invalid("source size overflow"))
    })
}

/// Prepare an immutable source/package pair without changing active HEAD or bins.
pub fn prepare(options: StageOptions, download: &impl super::Download) -> Result<String> {
    let root = options.root.canonicalize()?;
    let previous = checkout_sha(&root)?;
    let source = options
        .source
        .unwrap_or_else(|| root.clone())
        .canonicalize()?;
    let target = git(
        &source,
        &[
            "rev-parse",
            "--verify",
            "--end-of-options",
            &format!("{}^{{commit}}", options.target),
        ],
    )?
    .trim()
    .to_owned();
    if !identity::hex(&target, 40) {
        return Err(invalid("target is not an exact source commit"));
    }
    if options.ff_only {
        git(&source, &["merge-base", "--is-ancestor", &previous, &target])?;
    }
    let mut remotes = config_values(&root, "^(remote|url)\\.")?;
    let branch = if options.detach {
        None
    } else {
        options.branch.or_else(|| {
            git(&root, &["branch", "--show-current"])
                .ok()
                .map(|branch| branch.trim().to_owned())
                .filter(|branch| !branch.is_empty())
        })
    };
    let reference = options
        .target
        .strip_prefix("refs/remotes/")
        .unwrap_or(&options.target);
    let remote_target = reference.split_once('/').filter(|(remote, _)| {
        remotes
            .iter()
            .any(|(key, _)| key == &format!("remote.{remote}.url"))
    });
    let tracking = branch.as_ref().and_then(|branch| {
        let remote = remote_target
            .map(|(remote, _)| remote.to_owned())
            .or_else(|| {
                git(
                    &root,
                    &["config", "--get", &format!("branch.{branch}.remote")],
                )
                .ok()
                .map(|v| v.trim().to_owned())
            })
            .unwrap_or_else(|| "origin".into());
        if remote != "."
            && !remotes
                .iter()
                .any(|(key, _)| key == &format!("remote.{remote}.url"))
        {
            return None;
        }
        let merge = remote_target
            .map(|(_, branch)| format!("refs/heads/{branch}"))
            .or_else(|| {
                git(
                    &root,
                    &["config", "--get", &format!("branch.{branch}.merge")],
                )
                .ok()
                .map(|v| v.trim().to_owned())
            })
            .unwrap_or_else(|| format!("refs/heads/{branch}"));
        Some((remote, merge))
    });
    // The automatic updater filters its overlay, not the active checkout.
    // Carry only the two Git partial-clone settings across the first update.
    // Never take URLs, credentials, refspecs or rewrites from the overlay.
    let native_source = !options.device_build
        && branch.as_deref().is_some_and(prebuilt_source::enabled)
        && root.join("rust/runtime-manifest.json").is_file()
        && root.join("rust/bin/openpilot-runtime-install").is_file();
    if native_source
        && root != source
        && !remotes.iter().any(|(k, _)| {
            matches!(
                k.as_str(),
                "remote.origin.promisor" | "remote.origin.partialclonefilter"
            )
        })
    {
        let origin = remotes.iter().find(|(k, _)| k == "remote.origin.url");
        let overlay = config_values(
            &source,
            "^remote\\.origin\\.(url|promisor|partialclonefilter)$",
        )?;
        if origin.is_some()
            && origin == overlay.iter().find(|(k, _)| k == "remote.origin.url")
            && overlay
                .iter()
                .any(|(k, v)| k == "remote.origin.promisor" && v == "true")
        {
            if let Some(filter) = overlay.iter().find(|(k, v)| {
                k == "remote.origin.partialclonefilter"
                    && matches!(v.as_str(), "blob:none" | "blob:limit=262144")
            }) {
                let index = remotes
                    .iter()
                    .rposition(|(k, _)| k.starts_with("remote.origin."))
                    .unwrap();
                remotes.insert(index + 1, ("remote.origin.promisor".into(), "true".into()));
                remotes.insert(index + 2, filter.clone());
            }
        }
    }
    let staging = resolve_staging(options.staging, &root);
    fs::create_dir_all(&staging)?;
    let staging = staging.canonicalize()?;
    if staging.starts_with(&root)
        || root.starts_with(&staging)
        || fs::metadata(&root)?.dev() != fs::metadata(&staging)?.dev()
    {
        return Err(invalid(
            "source and staging must be separate directories on the same filesystem",
        ));
    }
    let _lock = acquire(&staging)?;
    if staging.join(JOURNAL).try_exists()? {
        return Err(invalid(
            "pending activation journal requires startup recovery",
        ));
    }
    clean_pending(&staging)?;
    let finalized = staging.join("finalized");
    let previous_candidate = if finalized.try_exists()? {
        Some(directory_identity(&finalized)?)
    } else {
        None
    };
    if let Ok(ready) = read_ready(&finalized) {
        let actual_branch = git(&finalized, &["branch", "--show-current"])?;
        let tracking_matches = branch.as_ref().is_none_or(|branch| {
            let actual = git(
                &finalized,
                &["config", "--get", &format!("branch.{branch}.remote")],
            )
            .ok()
            .map(|remote| {
                (
                    remote.trim().to_owned(),
                    git(
                        &finalized,
                        &["config", "--get", &format!("branch.{branch}.merge")],
                    )
                    .unwrap_or_default()
                    .trim()
                    .to_owned(),
                )
            });
            actual == tracking
        });
        if !ready.device_build
            && !options.device_build
            && ready.target_commit == target
            && ready.previous_commit == previous
            && actual_branch.trim() == branch.as_deref().unwrap_or("")
            && config_values(&finalized, "^(remote|url)\\.")? == remotes
            && tracking_matches
            && verify(&finalized, &ready).is_ok()
        {
            ensure_overlay_consistent(&finalized)?;
            return Ok(target);
        }
    }
    let common = PathBuf::from(
        git(
            &source,
            &["rev-parse", "--path-format=absolute", "--git-common-dir"],
        )?
        .trim(),
    );
    let excluded = if native_source {
        let entries = git(
            &source,
            &["ls-tree", &target, "--", prebuilt_source::REALITY],
        )?;
        prebuilt_source::exclusions(&entries)
    } else {
        Vec::new()
    };
    let source_bytes = if !excluded.is_empty() {
        selected_source_bytes(&source, &target, &excluded, &staging)?
    } else {
        git(&source, &["ls-tree", "-r", "-l", &target])?
            .lines()
            .try_fold(0_u64, |bytes, line| {
                let size = line
                    .split_whitespace()
                    .nth(3)
                    .and_then(|size| size.parse::<u64>().ok())
                    .unwrap_or(0);
                bytes
                    .checked_add(size)
                    .ok_or_else(|| invalid("source size overflow"))
            })?
    };
    let hardlink_objects = !common.join("objects/info/alternates").exists()
        && fs::metadata(&common).is_ok_and(|m| m.dev() == fs::metadata(&staging).map(|s| s.dev()).unwrap_or(u64::MAX));
    let git_growth = if hardlink_objects {
        64 * 1024 * 1024
    } else {
        tree_bytes(&common)?
    };
    super::ensure_space(
        &staging,
        options.reserve,
        git_growth
            .checked_add(source_bytes)
            .ok_or_else(|| invalid("source size overflow"))?,
    )?;
    let pending = tempfile::Builder::new()
        .prefix(PENDING_PREFIX)
        .rand_bytes(PENDING_NONCE_LENGTH)
        .tempdir_in(&staging)?;
    let candidate = pending.path().join("checkout");
    clone_local_checkout(&source, &common, &candidate, &target)?;
    for (key, value) in &remotes {
        git(&candidate, &["config", "--local", "--add", key, value])?;
    }
    for (key, value) in config_values(&root, "^branch\\.")? {
        git(&candidate, &["config", "--local", "--add", &key, &value])?;
    }
    let upstreams = git(
        &source,
        &[
            "for-each-ref",
            "--format=%(objectname)%09%(refname)%09%(symref)",
            "refs/remotes/",
        ],
    )?;
    let heads = git(
        &root,
        &[
            "for-each-ref",
            "--format=%(objectname)%09%(refname)",
            "refs/heads/",
        ],
    )?;
    let mut parsed_upstreams = Vec::new();
    for line in upstreams.lines() {
        let fields: Vec<_> = line.split('\t').collect();
        if fields.len() != 3
            || !identity::hex(fields[0], 40)
            || !fields[1].starts_with("refs/remotes/")
            || (!fields[2].is_empty() && !fields[2].starts_with("refs/remotes/"))
        {
            return Err(invalid("invalid upstream branch identity"));
        }
        parsed_upstreams.push((fields[0], fields[1], fields[2]));
    }
    let mut parsed_heads = Vec::new();
    for line in heads.lines() {
        let (sha, reference) = line
            .split_once('\t')
            .ok_or_else(|| invalid("invalid source branch reference"))?;
        if !identity::hex(sha, 40) || !reference.starts_with("refs/heads/") {
            return Err(invalid("invalid source branch identity"));
        }
        parsed_heads.push((sha, reference));
    }
    let check_shas: Vec<&str> = parsed_upstreams
        .iter()
        .map(|(sha, _, _)| *sha)
        .chain(parsed_heads.iter().map(|(sha, _)| *sha))
        .collect();
    let present = existing_objects(&candidate, &check_shas)?;
    let mut copied_upstreams = std::collections::HashSet::new();
    for (sha, reference, symref) in &parsed_upstreams {
        if symref.is_empty() && present.contains(*sha) {
            git(&candidate, &["update-ref", reference, sha])?;
            copied_upstreams.insert(*reference);
        }
    }
    for (sha, reference, symref) in &parsed_upstreams {
        if !symref.is_empty()
            && present.contains(*sha)
            && copied_upstreams.contains(*symref)
        {
            git(&candidate, &["symbolic-ref", reference, symref])?;
        }
    }
    // Clone normally turns the other local branches into remote-tracking refs.
    // Keep the user's local branch names and commits in the new active checkout.
    for (sha, reference) in &parsed_heads {
        if present.contains(*sha) {
            git(&candidate, &["update-ref", reference, sha])?;
        }
    }

    // The durable selection stamp is generated state, not a local source edit.
    ensure_ready_excluded(&candidate)?;
    if !excluded.is_empty() {
        // This is a newly created independent candidate. Never change the
        // running checkout, its index, or a developer's sparse configuration.
        let mut patterns = String::from("/*\n");
        for path in &excluded {
            patterns.push_str(&format!("!/{path}\n"));
        }
        let mut rules = File::create_new(candidate.join(".git/info/sparse-checkout"))?;
        rules.write_all(patterns.as_bytes())?;
        rules.sync_all()?;
        git(
            &candidate,
            &["config", "--local", "core.sparseCheckoutCone", "false"],
        )?;
        git(
            &candidate,
            &["config", "--local", "core.sparseCheckout", "true"],
        )?;
    }
    if let Some(branch) = &branch {
        git(&candidate, &["check-ref-format", "--branch", branch])?;
        git(&candidate, &["checkout", "-B", branch, &target])?;
        if let Some((remote, merge)) = &tracking {
            git(
                &candidate,
                &[
                    "config",
                    "--replace-all",
                    &format!("branch.{branch}.remote"),
                    remote,
                ],
            )?;
            git(
                &candidate,
                &[
                    "config",
                    "--replace-all",
                    &format!("branch.{branch}.merge"),
                    merge,
                ],
            )?;
        }
    } else {
        git(&candidate, &["checkout", "--detach", &target])?;
    }
    let offline = options.offline.or_else(|| {
        super::repair_package(&finalized, &target).or_else(|| {
            if target == previous {
                super::repair_package(&root, &target)
            } else {
                None
            }
        })
    });
    let mut reuse_roots = options.reuse_roots;
    reuse_roots.push(root.clone());
    if finalized.is_dir() {
        reuse_roots.push(finalized.clone());
    }
    let force_device_build = options.device_build
        || std::env::var("SSIKSSIK_DEVICE_BUILD").as_deref() == Ok("1");
    // Prebuilt-only by default: never silently fall back to on-device Rust compilation
    // when CI has not published a runtime release yet.
    let allow_fallback = offline.is_none()
        && std::env::var("SSIKSSIK_ALLOW_DEVICE_BUILD_FALLBACK").as_deref() == Ok("1");
    let device_build = if force_device_build && offline.is_none() {
        stage_device_build_fallback(&root, &candidate, &previous, &target)?;
        println!(
            "Staged source for on-device Rust build ({target}); will compile automatically on reboot."
        );
        true
    } else {
        match super::run_with_cache(
            &Options {
                root: candidate.clone(),
                check: false,
                offline,
                reuse_roots,
                reserve_bytes: options.reserve,
            },
            download,
            Some(&staging),
        ) {
            Ok(()) => false,
            Err(crate::Error::NotFound(_))
                if allow_fallback
                    && candidate.join(DEVICE_BUILD_SCRIPT).is_file()
                    && root.join("rust/bin").exists() =>
            {
                stage_device_build_fallback(&root, &candidate, &previous, &target)?;
                println!(
                    "CI runtime release not yet published for {target}; staged source for on-device Rust build on next reboot."
                );
                true
            }
            Err(crate::Error::NotFound(_)) => {
                return Err(crate::Error::NotFound(format!(
                    "prebuilt runtime release not yet published for {target}"
                )));
            }
            Err(err) => return Err(err),
        }
    };
    let nonce = pending
        .path()
        .file_name()
        .and_then(|s| s.to_str())
        .and_then(pending_nonce)
        .ok_or_else(|| invalid("invalid update transaction nonce"))?
        .to_owned();
    let ready = Ready {
        schema: 1,
        previous_commit: previous,
        target_commit: target.clone(),
        nonce,
        device_build,
    };
    publish_ready(&root, &candidate, &ready, !device_build)?;
    if let Some(identity) = previous_candidate {
        unchanged_directory(&finalized, identity)?;
        rustix::fs::renameat_with(
            rustix::fs::CWD,
            &candidate,
            rustix::fs::CWD,
            &finalized,
            rustix::fs::RenameFlags::EXCHANGE,
        )
        .map_err(std::io::Error::from)?;
    } else {
        rustix::fs::renameat_with(
            rustix::fs::CWD,
            &candidate,
            rustix::fs::CWD,
            &finalized,
            rustix::fs::RenameFlags::NOREPLACE,
        )
        .map_err(std::io::Error::from)?;
    }
    sync_directory(pending.path())?;
    sync_directory(&staging)?;
    pending.close()?;
    sync_directory(&staging)?;
    Ok(target)
}

fn publish_ready(
    root: &Path,
    candidate: &Path,
    ready: &Ready,
    package_verified: bool,
) -> Result<()> {
    if package_verified {
        verify_git_checkout(candidate, ready)?;
    } else {
        verify(candidate, ready)?;
    }
    if checkout_sha(root)? != ready.previous_commit {
        return Err(invalid("active source changed while preparing update"));
    }
    sync_tree(candidate)?;
    write_json(&candidate.join(READY), ready)?;
    ensure_overlay_consistent(candidate)
}

/// Verify an independently finalized legacy updater checkout through the same
/// native package gate and durable selection stamp before startup activation.
pub fn adopt(options: StageOptions, download: &impl super::Download) -> Result<String> {
    let root = options.root.canonicalize()?;
    let staging = resolve_staging(options.staging, &root).canonicalize()?;
    if staging.starts_with(&root)
        || root.starts_with(&staging)
        || fs::metadata(&root)?.dev() != fs::metadata(&staging)?.dev()
    {
        return Err(invalid(
            "source and staging must be separate directories on the same filesystem",
        ));
    }
    let _lock = acquire(&staging)?;
    if staging.join(JOURNAL).try_exists()? {
        return Err(invalid(
            "pending activation journal requires startup recovery",
        ));
    }
    clean_pending(&staging)?;
    let candidate = staging.join("finalized");
    let target = checkout_sha(&candidate)?;
    let previous = checkout_sha(&root)?;
    if candidate.join(READY).try_exists()? {
        let ready = read_ready(&candidate)?;
        if ready.target_commit != target || ready.previous_commit != previous {
            return Err(invalid("another native update stamp already exists"));
        }
        verify(&candidate, &ready)?;
        ensure_ready_excluded(&candidate)?;
        ensure_overlay_consistent(&candidate)?;
        return Ok(target);
    }
    match fs::remove_file(candidate.join(".overlay_consistent")) {
        Ok(()) => sync_directory(&candidate)?,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => (),
        Err(error) => return Err(error.into()),
    }
    let mut reuse_roots = options.reuse_roots;
    reuse_roots.push(root.clone());
    super::run_with_cache(
        &Options {
            root: candidate.clone(),
            check: false,
            offline: options.offline,
            reuse_roots,
            reserve_bytes: options.reserve,
        },
        download,
        Some(&staging),
    )?;
    let token = tempfile::Builder::new()
        .prefix(".update-token-")
        .tempfile_in(&staging)?;
    let nonce = token
        .path()
        .file_name()
        .and_then(|name| name.to_str())
        .and_then(|name| name.strip_prefix(".update-token-"))
        .ok_or_else(|| invalid("invalid update token"))?
        .to_owned();
    let ready = Ready {
        schema: 1,
        previous_commit: previous,
        target_commit: target.clone(),
        nonce,
        device_build: false,
    };
    ensure_ready_excluded(&candidate)?;
    publish_ready(&root, &candidate, &ready, false)?;
    Ok(target)
}

/// Called by the native launcher before starting children, under its boot lock.
/// Atomic exchange keeps a complete checkout at the normal startup path at every
/// crash point. No nonatomic rename fallback is permitted on other filesystems.
pub fn activate(root: &Path, staging: &Path, params: &Path) -> Result<bool> {
    activate_with_spinner(root, staging, params, None)
}

/// Same as [`activate`], while permitting the launcher's own direct
/// `openpilot-spinner` child (which is terminated and reaped before launcher
/// handoff) to remain visible while verification and atomic exchange run.
pub fn activate_with_spinner(
    root: &Path,
    staging: &Path,
    params: &Path,
    exempt_spinner_pid: Option<u32>,
) -> Result<bool> {
    let Some((_lock, backup)) = activate_locked(root, staging, params, exempt_spinner_pid)? else {
        return Ok(false);
    };
    prune_old_backups(staging, &backup)?;
    sync_directory(staging)?;
    Ok(true)
}

/// Same as [`activate_with_spinner`], but only renames earlier rollback
/// checkouts aside (`.pruning-old_openpilot.<nonce>`) under the transaction
/// lock, so removing them does not delay startup. [`remove_pruned_backups`]
/// deletes them later; until then they only use disk space. A rollback
/// checkout made by a later activation is never renamed by this one.
pub fn activate_deferring_prune(
    root: &Path,
    staging: &Path,
    params: &Path,
    exempt_spinner_pid: Option<u32>,
) -> Result<bool> {
    let Some((_lock, backup)) = activate_locked(root, staging, params, exempt_spinner_pid)? else {
        return Ok(false);
    };
    // Activation already succeeded; a failure here only leaves the earlier
    // rollback checkouts for the next activation.
    if let Err(error) = set_aside_old_backups(staging, &backup) {
        eprintln!("runtime update: earlier rollback checkouts left in place: {error}");
    }
    Ok(true)
}

/// Returns the transaction lock still held, so the caller can finish work on
/// staging before another transaction starts.
fn activate_locked(
    root: &Path,
    staging: &Path,
    _params: &Path,
    exempt_spinner_pid: Option<u32>,
) -> Result<Option<(TransactionLock, PathBuf)>> {
    if !staging.try_exists()? {
        return Ok(None);
    }
    let root_identity = directory_identity(root)?;
    let staging_identity = directory_identity(staging)?;
    let physical_root = root.canonicalize()?;
    let physical_staging = staging.canonicalize()?;
    if physical_root.starts_with(&physical_staging)
        || physical_staging.starts_with(&physical_root)
        || root_identity.0 != staging_identity.0
    {
        return Err(invalid(
            "source and staging must be separate real directories on the same filesystem",
        ));
    }
    let lock = acquire(staging)?;
    let journal = staging.join(JOURNAL);
    let finalized = staging.join("finalized");
    let pending = match fs::symlink_metadata(&journal) {
        Ok(metadata) if metadata.is_file() => Some(identity::read_json::<Ready>(&journal)?),
        Ok(_) => return Err(invalid("native update journal is not a regular file")),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(e.into()),
    };
    let recovering = pending.is_some();
    let ready = match pending {
        Some(ready) => {
            ready.validate()?;
            ready
        }
        None => {
            let ready_path = finalized.join(READY);
            match fs::symlink_metadata(&ready_path) {
                Ok(metadata) if metadata.is_file() => match read_ready(&finalized) {
                    Ok(ready) => ready,
                    Err(error) => {
                        eprintln!(
                            "native update rejected: invalid readiness marker at {}: {error}",
                            ready_path.display()
                        );
                        return Ok(None);
                    }
                },
                Ok(_) => {
                    eprintln!(
                        "native update rejected: readiness marker is not a regular file: {}",
                        ready_path.display()
                    );
                    return Ok(None);
                }
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
                Err(e) => {
                    eprintln!(
                        "native update rejected: cannot inspect readiness marker at {}: {e}",
                        ready_path.display()
                    );
                    return Ok(None);
                }
            }
        }
    };
    let exchanged = recovering && read_ready(root).is_ok_and(|actual| actual == ready);
    let readers = identity::activation_readers();
    let started = Instant::now();
    let mut verify_ms = 0;
    let mut exchange_ms = 0;
    // Set only when this call exchanged the checkout it verified.
    let mut exchanged_candidate = None;
    if !exchanged {
        if checkout_sha(root)? != ready.previous_commit {
            if recovering {
                return Err(invalid(
                    "active source changed during native update recovery",
                ));
            }
            eprintln!("native update postponed: active source changed since staging");
            return Ok(None);
        }
        if recovering && read_ready(&finalized)? != ready {
            return Err(invalid("native update readiness does not match journal"));
        }
        let candidate_identity = match directory_identity(&finalized) {
            Ok(identity) => identity,
            Err(error) if !recovering => {
                eprintln!("native update rejected: invalid staged checkout: {error}");
                return Ok(None);
            }
            Err(error) => return Err(error),
        };
        let verify_started = Instant::now();
        if let Err(error) = verify_with(&finalized, &ready, readers) {
            if recovering {
                return Err(error);
            }
            eprintln!("native update rejected: staged checkout failed verification: {error}");
            return Ok(None);
        }
        verify_ms = verify_started.elapsed().as_millis();
        require_fresh_start(root, exempt_spinner_pid)?;
        if !recovering {
            write_json(&journal, &ready)?;
        }
        // Recheck namespace identity immediately before exchange. The owned
        // transaction/boot locks exclude cooperating writers; do not exchange a
        // checkout or staging path replaced during Git/package verification.
        unchanged_directory(root, root_identity)?;
        unchanged_directory(staging, staging_identity)?;
        unchanged_directory(&finalized, candidate_identity)?;
        let exchange_started = Instant::now();
        rustix::fs::renameat_with(
            rustix::fs::CWD,
            root,
            rustix::fs::CWD,
            &finalized,
            rustix::fs::RenameFlags::EXCHANGE,
        )
        .map_err(std::io::Error::from)?;
        sync_directory(
            root.parent()
                .ok_or_else(|| invalid("active root has no parent"))?,
        )?;
        sync_directory(staging)?;
        exchange_ms = exchange_started.elapsed().as_millis();
        exchanged_candidate = Some(candidate_identity);
    }
    // Verify again at the active path: a staging-relative symlink can resolve
    // differently after the exchange, and the new launcher runs before its own
    // package check. The first pass left the files in page cache.
    let post_started = Instant::now();
    verify_with(root, &ready, readers)?;
    if let Some(candidate) = exchanged_candidate {
        unchanged_directory(root, candidate)?;
    }
    if read_ready(root)? != ready {
        return Err(invalid(
            "active checkout readiness does not match the update",
        ));
    }
    let post_verify_ms = post_started.elapsed().as_millis();
    let backup = ready.backup(staging);
    // The kept rollback checkout must be the real previous checkout, never a
    // symlink: earlier rollback checkouts are removed next to it.
    if finalized.try_exists()? {
        directory_identity(&finalized)?;
        if backup.try_exists()? || checkout_sha(&finalized)? != ready.previous_commit {
            return Err(invalid(
                "conflicting native update backup; preserving both checkouts",
            ));
        }
        fs::rename(&finalized, &backup)?;
        sync_directory(staging)?;
    } else if directory_identity(&backup).is_err()
        || checkout_sha(&backup)? != ready.previous_commit
    {
        return Err(invalid("native update backup is missing"));
    }
    fs::remove_file(journal)?;
    sync_directory(staging)?;
    eprintln!(
        "runtime update: verify_ms={verify_ms} readers={readers} exchange_ms={exchange_ms} post_verify_ms={post_verify_ms} total_ms={}",
        started.elapsed().as_millis()
    );
    Ok(Some((lock, backup)))
}

const PRUNING_PREFIX: &str = ".pruning-";

fn set_aside_old_backups(staging: &Path, keep: &Path) -> Result<()> {
    let keep_name = keep.file_name();
    let mut left = 0;
    for entry in fs::read_dir(staging)? {
        let entry = entry?;
        let name = entry.file_name();
        if Some(name.as_os_str()) == keep_name
            || !name.to_str().is_some_and(backup_name)
            || !entry.file_type()?.is_dir()
        {
            continue;
        }
        let mut aside = OsString::from(PRUNING_PREFIX);
        aside.push(&name);
        match rustix::fs::renameat_with(
            rustix::fs::CWD,
            entry.path(),
            rustix::fs::CWD,
            staging.join(aside),
            rustix::fs::RenameFlags::NOREPLACE,
        ) {
            Ok(()) => (),
            // An unfinished removal of the same name; the next activation retries.
            Err(rustix::io::Errno::EXIST) => left += 1,
            Err(error) => return Err(std::io::Error::from(error).into()),
        }
    }
    sync_directory(staging)?;
    if left > 0 {
        eprintln!("runtime update: {left} earlier rollback checkout(s) left for the next update");
    }
    Ok(())
}

/// Delete rollback checkouts renamed aside by [`activate_deferring_prune`],
/// including removals a reboot interrupted. Returns how many were removed.
pub fn remove_pruned_backups(staging: &Path) -> Result<usize> {
    remove_pruned_backups_while(staging, || true).map(|(removed, _)| removed)
}

/// Same as [`remove_pruned_backups`], but stops between entries once
/// `keep_going` returns false; a later call removes the rest. Also returns
/// whether nothing is left. Needs no transaction lock: nothing else creates,
/// reads or removes these names, so a staging updater is never kept waiting.
///
/// Removing a hard link changes the link count and ctime of files still shared
/// with the active checkout, which package checks treat as a change. Run this
/// only after the launcher's package check, and stop it before another starts.
pub fn remove_pruned_backups_while(
    staging: &Path,
    mut keep_going: impl FnMut() -> bool,
) -> Result<(usize, bool)> {
    use rustix::{fs::OFlags, io::Errno};
    // Work relative to directory descriptors opened without following symlinks,
    // so replacing any path component with a symlink cannot redirect removal.
    let staging_fd = match rustix::fs::open(
        staging,
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
        rustix::fs::Mode::empty(),
    ) {
        Ok(fd) => fd,
        Err(Errno::NOENT) => return Ok((0, true)),
        Err(Errno::LOOP | Errno::NOTDIR) => {
            return Err(invalid("native staging must be a real directory"))
        }
        Err(error) => return Err(std::io::Error::from(error).into()),
    };
    let mut aside = Vec::new();
    for entry in rustix::fs::Dir::read_from(&staging_fd).map_err(std::io::Error::from)? {
        let entry = entry.map_err(std::io::Error::from)?;
        let pruning = entry
            .file_name()
            .to_str()
            .ok()
            .and_then(|name| name.strip_prefix(PRUNING_PREFIX))
            .is_some_and(backup_name);
        if pruning && entry_is_directory(staging_fd.as_fd(), &entry) {
            aside.push(entry.file_name().to_owned());
        }
    }
    let mut removed = 0;
    let mut complete = true;
    for name in aside {
        if !remove_tree_at(staging_fd.as_fd(), &name, &mut keep_going)? {
            complete = false;
            break;
        }
        removed += 1;
    }
    rustix::fs::fsync(&staging_fd).map_err(std::io::Error::from)?;
    Ok((removed, complete))
}

/// Never follows a symlink: a symlink entry is itself the thing removed.
fn entry_is_directory(parent: BorrowedFd<'_>, entry: &rustix::fs::DirEntry) -> bool {
    use rustix::fs::FileType;
    match entry.file_type() {
        FileType::Directory => true,
        FileType::Unknown => rustix::fs::statat(
            parent,
            entry.file_name(),
            rustix::fs::AtFlags::SYMLINK_NOFOLLOW,
        )
        .is_ok_and(|stat| FileType::from_raw_mode(stat.st_mode as _) == FileType::Directory),
        _ => false,
    }
}

/// Remove `name` under `parent` without following symlinks. Returns false,
/// leaving the rest, once `keep_going` does.
fn remove_tree_at(
    parent: BorrowedFd<'_>,
    name: &CStr,
    keep_going: &mut impl FnMut() -> bool,
) -> Result<bool> {
    use rustix::{
        fs::{AtFlags, Mode, OFlags},
        io::Errno,
    };
    let io = std::io::Error::from;
    let dir = match rustix::fs::openat(
        parent,
        name,
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
        Mode::empty(),
    ) {
        Ok(fd) => fd,
        Err(Errno::NOENT) => return Ok(true),
        // Replaced by a symlink or file after it was listed: remove only that entry.
        Err(Errno::LOOP | Errno::NOTDIR) => {
            return match rustix::fs::unlinkat(parent, name, AtFlags::empty()) {
                Ok(()) | Err(Errno::NOENT) => Ok(true),
                Err(error) => Err(io(error).into()),
            };
        }
        Err(error) => return Err(io(error).into()),
    };
    // Directory reads may skip entries removed during iteration; read again.
    for _ in 0..3 {
        for entry in rustix::fs::Dir::read_from(&dir).map_err(io)? {
            let entry = entry.map_err(io)?;
            let child = entry.file_name();
            if matches!(child.to_bytes(), b"." | b"..") {
                continue;
            }
            if !keep_going() {
                return Ok(false);
            }
            if entry_is_directory(dir.as_fd(), &entry) {
                if !remove_tree_at(dir.as_fd(), child, keep_going)? {
                    return Ok(false);
                }
            } else {
                match rustix::fs::unlinkat(&dir, child, AtFlags::empty()) {
                    Ok(()) | Err(Errno::NOENT) => (),
                    Err(error) => return Err(io(error).into()),
                }
            }
        }
        match rustix::fs::unlinkat(parent, name, AtFlags::REMOVEDIR) {
            Ok(()) | Err(Errno::NOENT) => return Ok(true),
            Err(Errno::NOTEMPTY) => continue,
            Err(error) => return Err(io(error).into()),
        }
    }
    Err(invalid("rollback checkout kept changing during removal"))
}

fn backup_name(name: &str) -> bool {
    name.strip_prefix("old_openpilot.").is_some_and(|nonce| {
        !nonce.is_empty() && nonce.len() <= 32 && nonce.bytes().all(|b| b.is_ascii_alphanumeric())
    })
}

fn prune_old_backups(staging: &Path, keep: &Path) -> Result<()> {
    let keep_name = keep.file_name();
    for entry in fs::read_dir(staging)? {
        let entry = entry?;
        let name = entry.file_name();
        if Some(name.as_os_str()) == keep_name {
            continue;
        }
        if name.to_str().is_some_and(backup_name) && entry.file_type()?.is_dir() {
            fs::remove_dir_all(entry.path())?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn changed_directory_identity_is_rejected_without_removing_either_checkout() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("root");
        let original = temp.path().join("original");
        fs::create_dir(&root).unwrap();
        fs::write(root.join("source"), "old source").unwrap();
        let identity = directory_identity(&root).unwrap();
        fs::rename(&root, &original).unwrap();
        fs::create_dir(&root).unwrap();
        fs::write(root.join("source"), "replacement source").unwrap();
        assert!(unchanged_directory(&root, identity).is_err());
        assert_eq!(
            fs::read_to_string(original.join("source")).unwrap(),
            "old source"
        );
        assert_eq!(
            fs::read_to_string(root.join("source")).unwrap(),
            "replacement source"
        );
    }

    struct NoDownload;
    impl crate::Download for NoDownload {
        fn download(&self, url: &str, _destination: &Path, _max_bytes: u64) -> Result<()> {
            Err(invalid(format!(
                "unexpected network download in offline test: {url}"
            )))
        }
    }

    fn valid_aarch64_elf(tag: &[u8]) -> Vec<u8> {
        let mut bytes = vec![0_u8; 128];
        bytes[..7].copy_from_slice(b"\x7fELF\x02\x01\x01");
        bytes[18..20].copy_from_slice(&183_u16.to_le_bytes());
        bytes[20..24].copy_from_slice(&1_u32.to_le_bytes());
        bytes[52..54].copy_from_slice(&64_u16.to_le_bytes());
        let len = tag.len().min(64);
        bytes[64..64 + len].copy_from_slice(&tag[..len]);
        bytes
    }

    fn build_offline_package(dir: &Path, sha: &str, tag: &str) -> (PathBuf, PathBuf) {
        use flate2::{write::GzEncoder, Compression};
        use sha2::{Digest, Sha256};

        let mut entries: Vec<(String, Vec<u8>, bool)> = identity::REQUIRED
            .iter()
            .map(|name| {
                (
                    format!("rust/bin/{name}"),
                    valid_aarch64_elf(format!("{tag}-{name}").as_bytes()),
                    true,
                )
            })
            .collect();
        entries.push((
            "rust/bin/usbgpu-assets/model.bin".into(),
            format!("gpu-{tag}").into_bytes(),
            false,
        ));

        let manifest_files: Vec<_> = entries
            .iter()
            .map(|(path, bytes, executable)| {
                serde_json::json!({
                    "path": path,
                    "sha256": format!("{:x}", Sha256::digest(bytes)),
                    "executable": executable,
                })
            })
            .collect();
        let manifest_bytes = serde_json::to_vec(&serde_json::json!({
            "schema": 1,
            "source_commit": sha,
            "agnos_version": "20.8",
            "files": manifest_files,
        }))
        .unwrap();
        let manifest_sha256 = format!("{:x}", Sha256::digest(&manifest_bytes));

        let mut builder = tar::Builder::new(GzEncoder::new(Vec::new(), Compression::fast()));
        let mut unpacked_bytes = 0_u64;
        {
            let mut append_file = |path: &str, data: &[u8], mode: u32| {
                let mut header = tar::Header::new_ustar();
                header.set_size(data.len() as u64);
                header.set_mode(mode);
                header.set_entry_type(tar::EntryType::Regular);
                header.set_cksum();
                builder.append_data(&mut header, path, data).unwrap();
                unpacked_bytes += data.len() as u64;
            };
            append_file("rust/runtime-manifest.json", &manifest_bytes, 0o644);
            for (path, data, executable) in &entries {
                append_file(path, data, if *executable { 0o755 } else { 0o644 });
            }
        }
        let archive_bytes = builder.into_inner().unwrap().finish().unwrap();
        let archive_sha256 = format!("{:x}", Sha256::digest(&archive_bytes));
        let archive_name = format!("openpilot-rust-{sha}-aarch64.tar.gz");
        let descriptor = identity::Descriptor::V1(identity::DescriptorV1 {
            schema: 1,
            source_commit: sha.to_owned(),
            architecture: "aarch64".into(),
            agnos_version: "20.8".into(),
            manifest_sha256,
            archive: identity::Archive {
                name: archive_name.clone(),
                sha256: archive_sha256,
                bytes: archive_bytes.len() as u64,
                unpacked_bytes,
            },
        });
        let archive_path = dir.join(archive_name);
        let descriptor_path = dir.join(format!("runtime-release-{sha}.json"));
        fs::write(&archive_path, &archive_bytes).unwrap();
        fs::write(&descriptor_path, serde_json::to_vec(&descriptor).unwrap()).unwrap();
        (archive_path, descriptor_path)
    }

    fn init_repo(path: &Path) -> String {
        fs::create_dir_all(path.join("rust")).unwrap();
        git(path, &["init"]).unwrap();
        git(path, &["checkout", "-B", "main"]).unwrap();
        git(path, &["config", "user.name", "Test"]).unwrap();
        git(path, &["config", "user.email", "test@example.com"]).unwrap();
        git(path, &["config", "commit.gpgsign", "false"]).unwrap();
        fs::write(path.join("README.md"), "v1\n").unwrap();
        fs::write(path.join("rust/.keep"), "").unwrap();
        git(path, &["add", "-A"]).unwrap();
        git(path, &["commit", "-m", "v1"]).unwrap();
        checkout_sha(path).unwrap()
    }

    fn commit_file(path: &Path, file: &str, content: &str, message: &str) -> String {
        fs::write(path.join(file), content).unwrap();
        git(path, &["add", "-A"]).unwrap();
        git(path, &["commit", "-m", message]).unwrap();
        checkout_sha(path).unwrap()
    }

    fn stage_v1_to_v2(
        temp: &Path,
    ) -> (PathBuf, PathBuf, PathBuf, String, String, (PathBuf, PathBuf)) {
        let root = temp.join("openpilot");
        let source = temp.join("source");
        let staging = temp.join("safe_staging");
        let packages = temp.join("packages");
        fs::create_dir_all(&packages).unwrap();
        let v1 = init_repo(&root);
        output(
            git_command(temp)
                .args(["clone", "--no-hardlinks", "--dissociate", "--"])
                .arg(&root)
                .arg(&source),
        )
        .unwrap();
        git(&source, &["config", "user.name", "Test"]).unwrap();
        git(&source, &["config", "user.email", "test@example.com"]).unwrap();
        git(&source, &["config", "commit.gpgsign", "false"]).unwrap();
        let v2 = commit_file(&source, "README.md", "v2\n", "v2");
        let pkg = build_offline_package(&packages, &v2, "v2");
        let staged = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v2.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: Some(pkg.clone()),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap();
        assert_eq!(staged, v2);
        (root, source, staging, v1, v2, pkg)
    }

    #[test]
    fn corrupt_or_truncated_ready_marker_rejected_cleanly_without_touching_root() {
        let temp = tempfile::tempdir().unwrap();
        let params = temp.path().join("params");
        fs::create_dir_all(&params).unwrap();
        let (root, _, staging, v1, v2, _) = stage_v1_to_v2(temp.path());
        let finalized = staging.join("finalized");
        let ready_path = finalized.join(READY);

        // Truncated JSON when !recovering -> Ok(false), root untouched, no journal created.
        fs::write(&ready_path, b"{\"schema\":1,\"previous_commit\":").unwrap();
        assert!(!activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v1);
        assert_eq!(fs::read_to_string(root.join("README.md")).unwrap(), "v1\n");
        assert!(!staging.join(JOURNAL).exists());

        // Invalid schema version when !recovering -> Ok(false), root untouched.
        fs::write(
            &ready_path,
            serde_json::to_vec(&serde_json::json!({
                "schema": 99,
                "previous_commit": v1,
                "target_commit": v2,
                "nonce": "abc123",
            }))
            .unwrap(),
        )
        .unwrap();
        assert!(!activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v1);
        assert!(!staging.join(JOURNAL).exists());

        // Symlinked readiness marker when !recovering -> Ok(false), root untouched.
        let decoy = temp.path().join("decoy.json");
        fs::write(&decoy, b"{}").unwrap();
        fs::remove_file(&ready_path).unwrap();
        std::os::unix::fs::symlink(&decoy, &ready_path).unwrap();
        assert!(!activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v1);
        assert!(!staging.join(JOURNAL).exists());

        // Corrupt journal when recovering MUST stay a strict Err.
        fs::write(staging.join(JOURNAL), b"{corrupt-journal").unwrap();
        assert!(activate(&root, &staging, &params).is_err());
    }

    #[test]
    fn manifest_or_head_mismatch_in_finalized_rejected_without_touching_root() {
        // Subcase 1: Tampered binary in finalized fails manifest verification.
        let temp = tempfile::tempdir().unwrap();
        let params = temp.path().join("params");
        fs::create_dir_all(&params).unwrap();
        let (root, _, staging, v1, _, _) = stage_v1_to_v2(temp.path());
        let finalized = staging.join("finalized");
        let ready = read_ready(&finalized).unwrap();
        fs::write(finalized.join("rust/bin/openpilot-launch"), b"tampered").unwrap();

        assert!(!activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v1);
        assert_eq!(fs::read_to_string(root.join("README.md")).unwrap(), "v1\n");
        assert!(!staging.join(JOURNAL).exists());

        // When recovering == true (journal present), failed verify MUST return Err.
        write_json(&staging.join(JOURNAL), &ready).unwrap();
        assert!(activate(&root, &staging, &params).is_err());
        assert_eq!(checkout_sha(&root).unwrap(), v1);

        // Subcase 2: HEAD mismatch in finalized (extra commit after staging).
        let temp2 = tempfile::tempdir().unwrap();
        let params2 = temp2.path().join("params");
        fs::create_dir_all(&params2).unwrap();
        let (root2, _, staging2, v1_2, _, _) = stage_v1_to_v2(temp2.path());
        let finalized2 = staging2.join("finalized");
        git(&finalized2, &["config", "user.name", "Test"]).unwrap();
        git(&finalized2, &["config", "user.email", "test@example.com"]).unwrap();
        git(&finalized2, &["config", "commit.gpgsign", "false"]).unwrap();
        commit_file(&finalized2, "README.md", "v3\n", "unexpected v3");

        assert!(!activate(&root2, &staging2, &params2).unwrap());
        assert_eq!(checkout_sha(&root2).unwrap(), v1_2);
        assert!(!staging2.join(JOURNAL).exists());
    }

    #[test]
    fn deferred_prune_sets_aside_only_earlier_backups_and_removes_them_later() {
        let temp = tempfile::tempdir().unwrap();
        let params = temp.path().join("params");
        fs::create_dir_all(&params).unwrap();
        let (root, _, staging, v1, v2, _) = stage_v1_to_v2(temp.path());
        let older = staging.join("old_openpilot.olderA1");
        fs::create_dir_all(older.join("rust/bin")).unwrap();
        fs::write(older.join("rust/bin/payload"), b"old rollback").unwrap();
        let unrelated = staging.join("old_openpilot.not-a-nonce");
        fs::create_dir_all(&unrelated).unwrap();
        // A symlinked "backup" is never followed, renamed or removed.
        let outside = temp.path().join("outside");
        fs::create_dir_all(&outside).unwrap();
        fs::write(outside.join("keep-me"), b"outside").unwrap();
        let link = staging.join("old_openpilot.linkB2");
        std::os::unix::fs::symlink(&outside, &link).unwrap();
        let link_aside = staging.join(".pruning-old_openpilot.linkC3");
        std::os::unix::fs::symlink(&outside, &link_aside).unwrap();
        // A removal that a reboot interrupted earlier.
        let interrupted = staging.join(".pruning-old_openpilot.crashD4");
        fs::create_dir_all(interrupted.join("rust")).unwrap();
        let foreign = staging.join(".pruning-something-else");
        fs::create_dir_all(&foreign).unwrap();

        assert!(activate_deferring_prune(&root, &staging, &params, None).unwrap());
        let keep = staging.join(format!(
            "old_openpilot.{}",
            read_ready(&root).unwrap().nonce
        ));
        assert_eq!(checkout_sha(&root).unwrap(), v2);
        assert_eq!(checkout_sha(&keep).unwrap(), v1);
        assert!(!staging.join(JOURNAL).exists());
        // Activation only renamed the earlier rollback checkout aside.
        assert!(!older.exists());
        let older_aside = staging.join(".pruning-old_openpilot.olderA1");
        assert!(older_aside.join("rust/bin/payload").is_file());
        assert!(fs::symlink_metadata(&link)
            .unwrap()
            .file_type()
            .is_symlink());

        // A rollback checkout made by a later activation is not touched.
        let newer = staging.join("old_openpilot.newerE5");
        fs::create_dir_all(newer.join("rust")).unwrap();
        // No transaction lock needed: a staging updater holding it does not block.
        let held = OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(staging.join(".runtime-update.lock"))
            .unwrap();
        held.try_lock().unwrap();
        assert_eq!(remove_pruned_backups(&staging).unwrap(), 2);
        held.unlock().unwrap();
        assert!(!older_aside.exists() && !interrupted.exists());
        assert!(newer.is_dir() && keep.is_dir());
        assert!(
            unrelated.is_dir() && foreign.is_dir(),
            "only installer-named rollback checkouts are removed"
        );
        assert!(fs::symlink_metadata(&link_aside)
            .unwrap()
            .file_type()
            .is_symlink());
        assert!(outside.join("keep-me").is_file());
        assert_eq!(checkout_sha(&keep).unwrap(), v1);
        assert_eq!(checkout_sha(&root).unwrap(), v2);
        // Nothing left; repeated calls keep the rollback checkout.
        assert_eq!(remove_pruned_backups(&staging).unwrap(), 0);
        assert!(keep.is_dir());
    }

    #[test]
    fn set_aside_keeps_a_backup_whose_aside_name_is_taken() {
        let temp = tempfile::tempdir().unwrap();
        let staging = temp.path().join("safe_staging");
        let keep = staging.join("old_openpilot.keepA1");
        let older = staging.join("old_openpilot.olderB2");
        let taken = staging.join(".pruning-old_openpilot.olderB2");
        let other = staging.join("old_openpilot.otherC3");
        for dir in [&keep, &older, &taken, &other] {
            fs::create_dir_all(dir.join("rust")).unwrap();
        }
        fs::write(older.join("rust/marker"), b"original").unwrap();
        set_aside_old_backups(&staging, &keep).unwrap();
        assert!(
            older.join("rust/marker").is_file(),
            "never replaces an existing name"
        );
        assert!(!other.exists());
        assert!(staging.join(".pruning-old_openpilot.otherC3").is_dir());
        assert_eq!(remove_pruned_backups(&staging).unwrap(), 2);
        assert!(keep.is_dir() && older.is_dir() && !taken.exists());
    }

    #[test]
    fn pruned_backup_removal_stops_resumes_and_never_follows_staging_symlink() {
        let temp = tempfile::tempdir().unwrap();
        let staging = temp.path().join("safe_staging");
        let aside = staging.join(".pruning-old_openpilot.olderA1");
        for index in 0..5 {
            let dir = aside.join(format!("dir{index}"));
            fs::create_dir_all(&dir).unwrap();
            fs::write(dir.join("file"), b"rollback").unwrap();
        }
        // A symlink inside the tree is removed itself, never followed.
        let target = temp.path().join("target");
        fs::create_dir_all(&target).unwrap();
        fs::write(target.join("precious"), b"outside").unwrap();
        std::os::unix::fs::symlink(&target, aside.join("dir0/escape")).unwrap();
        let mut budget = 3;
        let (removed, complete) = remove_pruned_backups_while(&staging, || {
            budget -= 1;
            budget >= 0
        })
        .unwrap();
        assert_eq!((removed, complete), (0, false));
        assert!(aside.is_dir(), "stopping leaves the rest for a later call");
        assert_eq!(
            remove_pruned_backups_while(&staging, || true).unwrap(),
            (1, true)
        );
        assert!(!aside.exists());
        assert!(target.join("precious").is_file());

        // A staging path replaced by a symlink is refused; missing staging is empty.
        let elsewhere = temp.path().join("elsewhere");
        fs::create_dir_all(elsewhere.join(".pruning-old_openpilot.otherB2")).unwrap();
        let linked = temp.path().join("linked_staging");
        std::os::unix::fs::symlink(&elsewhere, &linked).unwrap();
        assert!(remove_pruned_backups(&linked).is_err());
        assert!(elsewhere.join(".pruning-old_openpilot.otherB2").is_dir());
        assert_eq!(
            remove_pruned_backups(&temp.path().join("missing")).unwrap(),
            0
        );
    }

    #[test]
    fn recovery_refuses_a_symlinked_rollback_checkout() {
        let temp = tempfile::tempdir().unwrap();
        let params = temp.path().join("params");
        fs::create_dir_all(&params).unwrap();
        let (root, _, staging, v1, v2, _) = stage_v1_to_v2(temp.path());
        let finalized = staging.join("finalized");
        let ready = read_ready(&finalized).unwrap();
        let backup = ready.backup(&staging);
        write_json(&staging.join(JOURNAL), &ready).unwrap();
        rustix::fs::renameat_with(
            rustix::fs::CWD,
            &root,
            rustix::fs::CWD,
            &finalized,
            rustix::fs::RenameFlags::EXCHANGE,
        )
        .unwrap();
        // The real previous checkout sits under another rollback name and the
        // kept name only links to it: removing "earlier" checkouts would lose it.
        let real = staging.join("old_openpilot.realA1");
        fs::rename(&finalized, &real).unwrap();
        std::os::unix::fs::symlink(&real, &backup).unwrap();
        assert!(activate_deferring_prune(&root, &staging, &params, None).is_err());
        assert!(staging.join(JOURNAL).exists());
        assert_eq!(checkout_sha(&real).unwrap(), v1);
        assert_eq!(checkout_sha(&root).unwrap(), v2);
    }

    #[test]
    fn interrupted_activation_recovery_and_params_preservation() {
        for stage in ["pre-exchange", "post-exchange", "post-backup"] {
            let temp = tempfile::tempdir().unwrap();
            let params_d = temp.path().join("params/d");
            fs::create_dir_all(&params_d).unwrap();
            let dongle_bytes = b"0123456789abcdef".to_vec();
            let binary_bytes = vec![0x00, 0x01, 0x7f, 0x80, 0xff, b'p', b'a', b'r', b'a', b'm'];
            fs::write(params_d.join("DongleId"), &dongle_bytes).unwrap();
            fs::write(params_d.join("CarParamsPersistent"), &binary_bytes).unwrap();

            let (root, _, staging, v1, v2, _) = stage_v1_to_v2(temp.path());
            let finalized = staging.join("finalized");
            let ready = read_ready(&finalized).unwrap();
            let backup = ready.backup(&staging);

            // Simulate crash at each recovery boundary.
            write_json(&staging.join(JOURNAL), &ready).unwrap();
            if stage == "post-exchange" || stage == "post-backup" {
                rustix::fs::renameat_with(
                    rustix::fs::CWD,
                    &root,
                    rustix::fs::CWD,
                    &finalized,
                    rustix::fs::RenameFlags::EXCHANGE,
                )
                .unwrap();
            }
            if stage == "post-backup" {
                fs::rename(&finalized, &backup).unwrap();
            }

            assert!(
                activate(&root, &staging, &temp.path().join("params")).unwrap(),
                "stage={stage}"
            );
            assert_eq!(checkout_sha(&root).unwrap(), v2, "stage={stage}");
            assert_eq!(
                fs::read_to_string(root.join("README.md")).unwrap(),
                "v2\n",
                "stage={stage}"
            );
            assert!(!staging.join(JOURNAL).exists(), "stage={stage}");
            assert!(!finalized.exists(), "stage={stage}");
            assert_eq!(checkout_sha(&backup).unwrap(), v1, "stage={stage}");
            assert_eq!(
                fs::read(params_d.join("DongleId")).unwrap(),
                dongle_bytes,
                "stage={stage}"
            );
            assert_eq!(
                fs::read(params_d.join("CarParamsPersistent")).unwrap(),
                binary_bytes,
                "stage={stage}"
            );
        }
    }

    #[test]
    fn ff_only_checks_source_ancestry_and_idempotent_prepare_restores_consistent_flag() {
        let temp = tempfile::tempdir().unwrap();
        let (root, source, staging, v1, v2, pkg_v2) = stage_v1_to_v2(temp.path());
        let finalized = staging.join("finalized");
        assert!(finalized.join(".overlay_consistent").is_file());

        // Delete .overlay_consistent and re-run prepare() with identical target:
        // must take the idempotent path (same inode) and recreate .overlay_consistent.
        let before_identity = directory_identity(&finalized).unwrap();
        fs::remove_file(finalized.join(".overlay_consistent")).unwrap();
        assert!(!finalized.join(".overlay_consistent").exists());
        let rerun = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v2.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: Some(pkg_v2),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap();
        assert_eq!(rerun, v2);
        assert_eq!(directory_identity(&finalized).unwrap(), before_identity);
        assert!(finalized.join(".overlay_consistent").is_file());

        // Create a non-ancestor orphan commit in source: --ff-only MUST reject it
        // without replacing the already staged valid candidate.
        git(&source, &["checkout", "--orphan", "diverged"]).unwrap();
        let diverged = commit_file(&source, "README.md", "diverged\n", "diverged");
        let packages = temp.path().join("packages");
        let pkg_div = build_offline_package(&packages, &diverged, "div");
        let error = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source),
                target: diverged,
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: Some(pkg_div),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap_err();
        assert!(
            error.to_string().contains("Git command failed"),
            "expected merge-base failure, got {error}"
        );
        assert_eq!(checkout_sha(&root).unwrap(), v1);
        assert_eq!(checkout_sha(&finalized).unwrap(), v2);
    }

    #[test]
    fn adopt_excludes_ready_marker_and_idempotent_adopt_restores_consistent_flag() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let staging = temp.path().join("safe_staging");
        let finalized = staging.join("finalized");
        let packages = temp.path().join("packages");
        fs::create_dir_all(&staging).unwrap();
        fs::create_dir_all(&packages).unwrap();
        let _v1 = init_repo(&root);
        output(
            git_command(temp.path())
                .args(["clone", "--no-hardlinks", "--dissociate", "--"])
                .arg(&root)
                .arg(&finalized),
        )
        .unwrap();
        git(&finalized, &["config", "user.name", "Test"]).unwrap();
        git(&finalized, &["config", "user.email", "test@example.com"]).unwrap();
        git(&finalized, &["config", "commit.gpgsign", "false"]).unwrap();
        let v2 = commit_file(&finalized, "README.md", "v2\n", "v2");
        let pkg = build_offline_package(&packages, &v2, "v2");

        let adopted = adopt(
            StageOptions {
                root: root.clone(),
                source: None,
                target: "HEAD".into(),
                staging: Some(staging.clone()),
                _params: None,
                branch: None,
                detach: false,
                ff_only: false,
                offline: Some(pkg.clone()),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap();
        assert_eq!(adopted, v2);
        assert!(finalized.join(".overlay_consistent").is_file());
        let exclude = fs::read_to_string(finalized.join(".git/info/exclude")).unwrap();
        assert_eq!(
            exclude
                .lines()
                .filter(|line| *line == format!("/{READY}"))
                .count(),
            1
        );
        let status = git(&finalized, &["status", "--porcelain"]).unwrap();
        assert!(!status.lines().any(|line| line.contains(READY)));

        // Remove .overlay_consistent and re-run adopt(): idempotent return restores it
        // without duplicating /{READY} in .git/info/exclude.
        fs::remove_file(finalized.join(".overlay_consistent")).unwrap();
        let adopted_again = adopt(
            StageOptions {
                root,
                source: None,
                target: "HEAD".into(),
                staging: Some(staging),
                _params: None,
                branch: None,
                detach: false,
                ff_only: false,
                offline: Some(pkg),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap();
        assert_eq!(adopted_again, v2);
        assert!(finalized.join(".overlay_consistent").is_file());
        let exclude_again = fs::read_to_string(finalized.join(".git/info/exclude")).unwrap();
        assert_eq!(
            exclude_again
                .lines()
                .filter(|line| *line == format!("/{READY}"))
                .count(),
            1
        );
    }

    #[test]
    fn resolve_staging_falls_back_to_updater_staging_root() {
        let root = Path::new("/data/openpilot");
        assert_eq!(
            resolve_staging_from(
                Some(PathBuf::from("/explicit")),
                Some(OsString::from("/from-staging-root")),
                Some(OsString::from("/from-updater-staging-root")),
                root
            ),
            PathBuf::from("/explicit")
        );
        assert_eq!(
            resolve_staging_from(
                None,
                Some(OsString::from("/from-staging-root")),
                Some(OsString::from("/from-updater-staging-root")),
                root
            ),
            PathBuf::from("/from-staging-root")
        );
        assert_eq!(
            resolve_staging_from(
                None,
                Some(OsString::from("")),
                Some(OsString::from("/from-updater-staging-root")),
                root
            ),
            PathBuf::from("/from-updater-staging-root")
        );
        assert_eq!(
            resolve_staging_from(
                None,
                None,
                Some(OsString::from("/from-updater-staging-root")),
                root
            ),
            PathBuf::from("/from-updater-staging-root")
        );
        assert_eq!(
            resolve_staging_from(None, None, None, root),
            PathBuf::from("/data/safe_staging")
        );
    }

    struct MapDownload {
        assets: std::collections::BTreeMap<String, Vec<u8>>,
        requested: std::sync::Mutex<Vec<String>>,
    }

    impl MapDownload {
        fn new() -> Self {
            Self {
                assets: std::collections::BTreeMap::new(),
                requested: std::sync::Mutex::new(Vec::new()),
            }
        }
        fn put(&mut self, url: impl Into<String>, bytes: Vec<u8>) {
            self.assets.insert(url.into(), bytes);
        }
        fn take_requested(&self) -> Vec<String> {
            std::mem::take(&mut *self.requested.lock().unwrap())
        }
    }

    impl crate::Download for MapDownload {
        fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()> {
            self.requested.lock().unwrap().push(url.to_owned());
            let Some(bytes) = self.assets.get(url) else {
                return Err(invalid(format!("missing mock release asset: {url}")));
            };
            if bytes.len() as u64 > max_bytes {
                return Err(invalid("mock asset exceeds max_bytes"));
            }
            fs::write(destination, bytes)?;
            Ok(())
        }
    }

    fn build_tar_gz(
        regulars: &[(String, Vec<u8>, u32)],
        symlinks: &[(String, String)],
    ) -> (Vec<u8>, u64) {
        use flate2::{write::GzEncoder, Compression};
        let mut builder = tar::Builder::new(GzEncoder::new(Vec::new(), Compression::fast()));
        let mut unpacked_bytes = 0_u64;
        for (path, data, mode) in regulars {
            let mut header = tar::Header::new_ustar();
            header.set_size(data.len() as u64);
            header.set_mode(*mode);
            header.set_entry_type(tar::EntryType::Regular);
            header.set_cksum();
            builder.append_data(&mut header, path, data.as_slice()).unwrap();
            unpacked_bytes += data.len() as u64;
        }
        for (path, target) in symlinks {
            let mut header = tar::Header::new_ustar();
            header.set_size(0);
            header.set_mode(0o777);
            header.set_entry_type(tar::EntryType::Symlink);
            header.set_cksum();
            builder.append_link(&mut header, path, target).unwrap();
        }
        let gz = builder.into_inner().unwrap().finish().unwrap();
        (gz, unpacked_bytes)
    }

    fn gzip_bytes(data: &[u8]) -> Vec<u8> {
        use flate2::{write::GzEncoder, Compression};
        let mut enc = GzEncoder::new(Vec::new(), Compression::fast());
        enc.write_all(data).unwrap();
        enc.finish().unwrap()
    }

    #[allow(clippy::too_many_arguments)]
    fn publish_v2_release(
        dl: &mut MapDownload,
        sha: &str,
        companions_tag: &str,
        bin_tag_for: impl Fn(&str) -> String,
        dbc_content: &[u8],
        lib_content: &[u8],
    ) {
        use sha2::{Digest, Sha256};

        let mut comp_regulars = vec![
            (
                "rust/bin/usbgpu-assets/model.bin".to_owned(),
                b"gpu-shared-model-bytes".to_vec(),
                0o644_u32,
            ),
            (
                "rust/bin/lib/libfoo.so.1.0".to_owned(),
                lib_content.to_vec(),
                0o644_u32,
            ),
        ];
        comp_regulars.sort_by(|a, b| a.0.cmp(&b.0));
        let comp_symlinks = vec![(
            "rust/bin/lib/libfoo.so.1".to_owned(),
            "libfoo.so.1.0".to_owned(),
        )];
        let (comp_gz, comp_unpacked) = build_tar_gz(&comp_regulars, &comp_symlinks);
        let comp_name = format!("{companions_tag}-aarch64.tar.gz");
        let comp_sha = format!("{:x}", Sha256::digest(&comp_gz));

        let mut bin_regulars = Vec::new();
        let mut delta_files = std::collections::BTreeMap::new();
        let base = format!(
            "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-{sha}"
        );
        for name in identity::REQUIRED {
            let rel = format!("rust/bin/{name}");
            let mut data = valid_aarch64_elf(format!("{}-{name}", bin_tag_for(name)).as_bytes());
            // Pad slightly with deterministic pseudorandom-like bytes so gzip differs cleanly.
            for i in 0..512_u32 {
                data.extend_from_slice(&(i.wrapping_mul(2654435761) ^ (name.len() as u32)).to_le_bytes());
            }
            let sha256 = format!("{:x}", Sha256::digest(&data));
            let gz = gzip_bytes(&data);
            let gz_sha256 = format!("{:x}", Sha256::digest(&gz));
            let asset = format!("bin-{name}.gz");
            dl.put(format!("{base}/{asset}"), gz.clone());
            delta_files.insert(
                PathBuf::from(&rel),
                identity::DeltaAsset {
                    asset,
                    sha256,
                    gz_sha256,
                    gz_bytes: gz.len() as u64,
                    bytes: data.len() as u64,
                    executable: true,
                },
            );
            bin_regulars.push((rel, data, 0o755_u32));
        }

        let meta_regulars = vec![(
            "rust/bin/radarcan-dbc/hyundai.dbc".to_owned(),
            dbc_content.to_vec(),
            0o644_u32,
        )];
        let (meta_gz, meta_unpacked) = build_tar_gz(&meta_regulars, &[]);
        let meta_name = format!("openpilot-metadata-{sha}-aarch64.tar.gz");
        let meta_sha = format!("{:x}", Sha256::digest(&meta_gz));

        let mut all_bin_regulars = bin_regulars.clone();
        all_bin_regulars.extend(meta_regulars.clone());
        all_bin_regulars.sort_by(|a, b| a.0.cmp(&b.0));
        let (bins_gz, bins_unpacked) = build_tar_gz(&all_bin_regulars, &[]);
        let bins_name = format!("openpilot-binaries-{sha}-aarch64.tar.gz");
        let bins_sha = format!("{:x}", Sha256::digest(&bins_gz));

        let mut manifest_files = Vec::new();
        for (path, data, mode) in comp_regulars
            .iter()
            .chain(all_bin_regulars.iter())
        {
            manifest_files.push(serde_json::json!({
                "path": path,
                "sha256": format!("{:x}", Sha256::digest(data)),
                "executable": (mode & 0o111) != 0,
            }));
        }
        manifest_files.push(serde_json::json!({
            "path": "rust/bin/lib/libfoo.so.1",
            "sha256": format!("{:x}", Sha256::digest(lib_content)),
            "executable": false,
        }));
        let manifest_bytes = serde_json::to_vec(&serde_json::json!({
            "schema": 1,
            "source_commit": sha,
            "agnos_version": "20.8",
            "files": manifest_files,
        }))
        .unwrap();
        let manifest_sha256 = format!("{:x}", Sha256::digest(&manifest_bytes));
        let unpacked_bytes = comp_unpacked + bins_unpacked;

        let descriptor = identity::Descriptor::V2(identity::DescriptorV2 {
            schema: 2,
            source_commit: sha.to_owned(),
            architecture: "aarch64".into(),
            agnos_version: "20.8".into(),
            manifest_sha256,
            manifest_bytes: manifest_bytes.len() as u64,
            unpacked_bytes,
            bundles: identity::Bundles {
                companions: identity::BundleArchive {
                    release_tag: companions_tag.to_owned(),
                    name: comp_name.clone(),
                    sha256: comp_sha,
                    bytes: comp_gz.len() as u64,
                    unpacked_bytes: comp_unpacked,
                },
                binaries: identity::BundleArchive {
                    release_tag: format!("runtime-{sha}"),
                    name: bins_name.clone(),
                    sha256: bins_sha,
                    bytes: bins_gz.len() as u64,
                    unpacked_bytes: bins_unpacked,
                },
                metadata: Some(identity::BundleArchive {
                    release_tag: format!("runtime-{sha}"),
                    name: meta_name.clone(),
                    sha256: meta_sha,
                    bytes: meta_gz.len() as u64,
                    unpacked_bytes: meta_unpacked,
                }),
            },
            delta_files,
        });
        dl.put(
            format!("https://github.com/ssikssik/ssikssik-pilot/releases/download/{companions_tag}/{comp_name}"),
            comp_gz,
        );
        dl.put(format!("{base}/{bins_name}"), bins_gz);
        dl.put(format!("{base}/{meta_name}"), meta_gz);
        dl.put(format!("{base}/runtime-manifest.json"), manifest_bytes);
        dl.put(
            format!("{base}/runtime-release.json"),
            serde_json::to_vec(&descriptor).unwrap(),
        );
    }

    #[test]
    fn schema_v2_incremental_reuses_hardlinks_fetches_only_changed_delta_and_prunes_old_backups() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let source = temp.path().join("source");
        let staging = temp.path().join("safe_staging");
        let params = temp.path().join("params");
        fs::create_dir_all(&params).unwrap();

        let v1 = init_repo(&root);
        output(
            git_command(temp.path())
                .args(["clone", "--no-hardlinks", "--dissociate", "--"])
                .arg(&root)
                .arg(&source),
        )
        .unwrap();
        git(&source, &["config", "user.name", "Test"]).unwrap();
        git(&source, &["config", "user.email", "test@example.com"]).unwrap();
        git(&source, &["config", "commit.gpgsign", "false"]).unwrap();

        let lib_elf = valid_aarch64_elf(b"libfoo-v1");
        let mut dl = MapDownload::new();
        publish_v2_release(
            &mut dl,
            &v1,
            "runtime-companions-1111222233334444",
            |_| "v1".into(),
            b"BO_ 100 MSG: 8 XXX\n",
            &lib_elf,
        );

        // 1. Fresh install on v1 downloads companions + binaries bundles.
        crate::run(
            &Options {
                root: root.clone(),
                check: false,
                offline: None,
                reuse_roots: Vec::new(),
                reserve_bytes: 0,
            },
            &dl,
        )
        .unwrap();
        let reqs_v1 = dl.take_requested();
        assert!(reqs_v1.iter().any(|u| u.contains("runtime-companions-1111222233334444")));
        assert!(reqs_v1.iter().any(|u| u.contains("openpilot-binaries-")));
        assert!(root.join("rust/bin/lib/libfoo.so.1").symlink_metadata().unwrap().file_type().is_symlink());
        let shared_ino = fs::metadata(root.join("rust/bin/usbgpu-assets/model.bin"))
            .unwrap()
            .ino();
        let unchanged_bin_ino = fs::metadata(root.join("rust/bin/openpilot-manager"))
            .unwrap()
            .ino();

        // 2. v2 changes ONLY 1 binary (openpilot-ssikssik-server): must reuse companions + 15 binaries
        //    via hardlink and download ONLY runtime-release.json, runtime-manifest.json, bin-openpilot-ssikssik-server.gz!
        let v2 = commit_file(&source, "README.md", "v2\n", "v2");
        publish_v2_release(
            &mut dl,
            &v2,
            "runtime-companions-1111222233334444",
            |name| if name == "openpilot-ssikssik-server" { "v2".into() } else { "v1".into() },
            b"BO_ 100 MSG: 8 XXX\n",
            &lib_elf,
        );
        prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v2.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &dl,
        )
        .unwrap();
        let reqs_v2 = dl.take_requested();
        assert_eq!(reqs_v2.len(), 3, "expected release+manifest+1 delta, got {reqs_v2:?}");
        assert!(reqs_v2[2].ends_with("/bin-openpilot-ssikssik-server.gz"));
        assert!(!reqs_v2.iter().any(|u| u.contains("companions")));
        assert!(!reqs_v2.iter().any(|u| u.contains("openpilot-binaries-")));

        assert!(activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v2);
        assert_eq!(
            fs::metadata(root.join("rust/bin/usbgpu-assets/model.bin")).unwrap().ino(),
            shared_ino,
            "companion file should be reused via hardlink"
        );
        assert_eq!(
            fs::metadata(root.join("rust/bin/openpilot-manager")).unwrap().ino(),
            unchanged_bin_ino,
            "unchanged binary should be reused via hardlink"
        );
        assert!(root.join("rust/bin/lib/libfoo.so.1").symlink_metadata().unwrap().file_type().is_symlink());

        // 3. v3 changes ONLY a DBC file: must download ONLY openpilot-metadata-*.tar.gz (0 companions, 0 binaries)!
        let v3 = commit_file(&source, "README.md", "v3\n", "v3");
        publish_v2_release(
            &mut dl,
            &v3,
            "runtime-companions-1111222233334444",
            |name| if name == "openpilot-ssikssik-server" { "v2".into() } else { "v1".into() },
            b"BO_ 100 MSG: 8 UPDATED_DBC\n",
            &lib_elf,
        );
        prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v3.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &dl,
        )
        .unwrap();
        let reqs_v3 = dl.take_requested();
        assert_eq!(reqs_v3.len(), 3, "expected release+manifest+metadata, got {reqs_v3:?}");
        assert!(reqs_v3[2].contains("openpilot-metadata-"));
        assert!(activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v3);

        // Verify older old_openpilot.* backup from v1->v2 was pruned, leaving only 1 backup (v2).
        let backups: Vec<_> = fs::read_dir(&staging)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| {
                e.file_name()
                    .to_str()
                    .is_some_and(|n| n.starts_with("old_openpilot."))
            })
            .collect();
        assert_eq!(backups.len(), 1, "expected exactly 1 retained rollback backup");
        assert_eq!(checkout_sha(&backups[0].path()).unwrap(), v2);

        // 4. v4 changes ALL 16 binaries: automatically selects binaries bundle (still 0 companions!).
        let v4 = commit_file(&source, "README.md", "v4\n", "v4");
        publish_v2_release(
            &mut dl,
            &v4,
            "runtime-companions-1111222233334444",
            |_| "v4-all".into(),
            b"BO_ 100 MSG: 8 UPDATED_DBC\n",
            &lib_elf,
        );
        prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v4.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &dl,
        )
        .unwrap();
        let reqs_v4 = dl.take_requested();
        assert_eq!(reqs_v4.len(), 3, "expected release+manifest+binaries bundle, got {reqs_v4:?}");
        assert!(reqs_v4[2].contains("openpilot-binaries-"));
        assert!(!reqs_v4.iter().any(|u| u.contains("companions")));
    }

    #[test]
    fn schema_v2_rejects_tampered_delta_without_touching_active_root() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let source = temp.path().join("source");
        let staging = temp.path().join("safe_staging");

        let v1 = init_repo(&root);
        output(
            git_command(temp.path())
                .args(["clone", "--no-hardlinks", "--dissociate", "--"])
                .arg(&root)
                .arg(&source),
        )
        .unwrap();
        git(&source, &["config", "user.name", "Test"]).unwrap();
        git(&source, &["config", "user.email", "test@example.com"]).unwrap();
        git(&source, &["config", "commit.gpgsign", "false"]).unwrap();

        let lib_elf = valid_aarch64_elf(b"libfoo-v1");
        let mut dl = MapDownload::new();
        publish_v2_release(
            &mut dl,
            &v1,
            "runtime-companions-aaaa222233334444",
            |_| "v1".into(),
            b"BO_ 100 MSG: 8 XXX\n",
            &lib_elf,
        );
        crate::run(
            &Options {
                root: root.clone(),
                check: false,
                offline: None,
                reuse_roots: Vec::new(),
                reserve_bytes: 0,
            },
            &dl,
        )
        .unwrap();

        let v2 = commit_file(&source, "README.md", "v2\n", "v2");
        publish_v2_release(
            &mut dl,
            &v2,
            "runtime-companions-aaaa222233334444",
            |name| if name == "openpilot-ssikssik-server" { "v2".into() } else { "v1".into() },
            b"BO_ 100 MSG: 8 XXX\n",
            &lib_elf,
        );
        let tampered_url = format!(
            "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-{v2}/bin-openpilot-ssikssik-server.gz"
        );
        let orig = dl.assets.get(&tampered_url).unwrap().clone();
        let mut bad = orig;
        bad[0] ^= 0xff;
        dl.put(tampered_url, bad);

        let err = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source),
                target: v2,
                staging: Some(staging),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &dl,
        )
        .unwrap_err();
        assert!(err.to_string().contains("SHA-256 mismatch"), "got {err}");
        assert_eq!(checkout_sha(&root).unwrap(), v1);
    }

    #[test]
    fn prebuilt_reality_stage_keeps_view_bin_and_skips_python_files_offline() {
        let temp = tempfile::tempdir().unwrap();
        let origin = temp.path().join("origin");
        let root = temp.path().join("device");
        let staging = temp.path().join("staging");
        let packages = temp.path().join("packages");
        fs::create_dir_all(&packages).unwrap();
        let base = init_repo(&origin);
        let branch = "ssikssik-rust";
        git(&origin, &["checkout", "-b", branch]).unwrap();
        git(&origin, &["config", "uploadpack.allowFilter", "true"]).unwrap();
        output(
            git_command(temp.path())
                .args(["clone", "--depth=1", "--branch", branch, "--"])
                .arg(format!("file://{}", origin.display()))
                .arg(&root),
        )
        .unwrap();
        let overlay = temp.path().join("overlay");
        output(
            git_command(temp.path())
                .args(["clone", "--depth=1", "--branch", branch, "--"])
                .arg(format!("file://{}", origin.display()))
                .arg(&overlay),
        )
        .unwrap();
        let initial_config = fs::read(root.join(".git/config")).unwrap();
        fs::create_dir_all(root.join("rust/bin")).unwrap();
        fs::write(root.join("rust/runtime-manifest.json"), b"{}").unwrap();
        fs::write(root.join("rust/bin/openpilot-runtime-install"), b"test").unwrap();
        let dir = prebuilt_source::REALITY;
        let python = ["view.npz", "programs_3b989fece30d5def.pkl.zst"];
        fs::create_dir_all(origin.join(dir)).unwrap();
        for (i, name) in python.iter().enumerate() {
            fs::write(origin.join(dir).join(name), vec![i as u8; 300_000]).unwrap();
        }
        fs::write(origin.join(dir).join("view.bin"), b"native").unwrap();
        fs::write(origin.join("view.npz"), b"other").unwrap();
        git(&origin, &["add", "-f", "--", dir, "view.npz"]).unwrap();
        git(&origin, &["commit", "-m", "next native version"]).unwrap();
        let target = checkout_sha(&origin).unwrap();
        git(
            &overlay,
            &[
                "fetch",
                "--no-tags",
                "--filter=blob:limit=256k",
                "origin",
                branch,
            ],
        )
        .unwrap();
        fs::rename(&origin, temp.path().join("disconnected")).unwrap();
        let pkg = build_offline_package(&packages, &target, "v3");
        prepare(
            StageOptions {
                root: root.clone(),
                source: Some(overlay),
                target: target.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some(branch.into()),
                detach: false,
                ff_only: true,
                offline: Some(pkg),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap();
        let staged = staging.join("finalized");
        assert_eq!(checkout_sha(&root).unwrap(), base);
        assert!(!root.join(".git/info/sparse-checkout").exists());
        assert_eq!(fs::read(root.join(".git/config")).unwrap(), initial_config);
        assert_eq!(
            git(&staged, &["config", "remote.origin.promisor"])
                .unwrap()
                .trim(),
            "true"
        );
        assert_eq!(
            git(&staged, &["config", "remote.origin.partialclonefilter"])
                .unwrap()
                .trim(),
            "blob:limit=262144"
        );
        git(&staged, &["fsck", "--connectivity-only"]).unwrap();
        assert_eq!(checkout_sha(&staged).unwrap(), target);
        assert_eq!(
            fs::read(staged.join(dir).join("view.bin")).unwrap(),
            b"native"
        );
        assert_eq!(fs::read(staged.join("view.npz")).unwrap(), b"other");
        for name in python {
            assert!(!staged.join(dir).join(name).exists());
            assert!(
                git(&staged, &["ls-files", "-t", "--", &format!("{dir}{name}")])
                    .unwrap()
                    .starts_with("S ")
            );
        }
        let missing = git(
            &staged,
            &[
                "rev-list",
                "--objects",
                "--missing=print",
                "--no-object-names",
                "HEAD^{tree}",
            ],
        )
        .unwrap();
        assert_eq!(
            missing.lines().filter(|line| line.starts_with('?')).count(),
            2
        );
        assert_eq!(
            git(&staged, &["diff", "--name-only", "HEAD", "--"]).unwrap(),
            ""
        );
        verify(&staged, &read_ready(&staged).unwrap()).unwrap();
        // A later full-source checkout can still recover the deferred inputs.
        fs::rename(temp.path().join("disconnected"), &origin).unwrap();
        git(&staged, &["sparse-checkout", "disable"]).unwrap();
        for name in python {
            assert_eq!(
                fs::read(staged.join(dir).join(name)).unwrap(),
                fs::read(origin.join(dir).join(name)).unwrap()
            );
        }
        fs::write(staged.join(dir).join("view.bin"), b"changed").unwrap();
        assert!(verify(&staged, &read_ready(&staged).unwrap()).is_err());
    }

    #[test]
    fn prebuilt_stage_keeps_partial_history_and_complete_target_offline() {
        let temp = tempfile::tempdir().unwrap();
        let origin = temp.path().join("origin");
        let root = temp.path().join("device");
        let staging = temp.path().join("staging");
        let packages = temp.path().join("packages");
        fs::create_dir_all(&packages).unwrap();
        let base = init_repo(&origin);
        git(&origin, &["config", "uploadpack.allowFilter", "true"]).unwrap();
        git(
            &origin,
            &["config", "uploadpack.allowReachableSHA1InWant", "true"],
        )
        .unwrap();
        output(
            git_command(temp.path())
                .args(["clone", "--depth=1", "--branch", "main", "--"])
                .arg(format!("file://{}", origin.display()))
                .arg(&root),
        )
        .unwrap();
        let previous = commit_file(&origin, "weights", &"old".repeat(100_000), "unreleased");
        let expected = "new".repeat(100_000);
        let target = commit_file(&origin, "weights", &expected, "ready");
        git(
            &root,
            &[
                "fetch",
                "--no-tags",
                "--filter=blob:limit=256k",
                "origin",
                "main",
            ],
        )
        .unwrap();
        let hash = git(&origin, &["rev-parse", "HEAD:weights"]).unwrap();
        git(
            &root,
            &[
                "-c",
                "fetch.negotiationAlgorithm=noop",
                "fetch",
                "--no-tags",
                "--no-write-fetch-head",
                "--filter=blob:none",
                "--refmap=",
                "origin",
                hash.trim(),
            ],
        )
        .unwrap();
        let missing = |path: &Path, rev: &str| {
            git(
                path,
                &[
                    "rev-list",
                    "--objects",
                    "--missing=print",
                    "--no-object-names",
                    &format!("{rev}^{{tree}}"),
                ],
            )
            .unwrap()
            .lines()
            .any(|line| line.starts_with('?'))
        };
        assert!(missing(&root, &previous));
        assert!(!missing(&root, &target));
        fs::rename(&origin, temp.path().join("disconnected")).unwrap();
        let pkg = build_offline_package(&packages, &target, "v3");
        prepare(
            StageOptions {
                root: root.clone(),
                source: None,
                target: target.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: Some(pkg),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap();
        let finalized = staging.join("finalized");
        assert_eq!(checkout_sha(&root).unwrap(), base);
        assert_eq!(checkout_sha(&finalized).unwrap(), target);
        assert_eq!(
            fs::read_to_string(finalized.join("weights")).unwrap(),
            expected
        );
        assert!(missing(&finalized, &previous));
        assert!(!missing(&finalized, &target));
        assert_eq!(
            git(&finalized, &["config", "remote.origin.promisor"])
                .unwrap()
                .trim(),
            "true"
        );
        let pack = ".git/objects/pack";
        let marker = fs::read_dir(root.join(pack))
            .unwrap()
            .map(|item| item.unwrap().path())
            .find(|p| p.extension().is_some_and(|ext| ext == "promisor"))
            .unwrap();
        let staged = finalized.join(pack).join(marker.file_name().unwrap());
        assert_eq!(fs::read(&marker).unwrap(), fs::read(&staged).unwrap());
        assert_ne!(
            fs::metadata(&marker).unwrap().ino(),
            fs::metadata(&staged).unwrap().ino()
        );
        assert_eq!(
            fs::metadata(marker.with_extension("pack")).unwrap().ino(),
            fs::metadata(staged.with_extension("pack")).unwrap().ino()
        );
        git(&finalized, &["fsck", "--connectivity-only"]).unwrap();
    }

    #[test]
    fn fast_clone_preserves_shallow_boundary_hardlinks_packs_and_skips_orphan_tmp_packs() {
        let temp = tempfile::tempdir().unwrap();
        let origin = temp.path().join("origin");
        let root = temp.path().join("openpilot");
        let staging = temp.path().join("safe_staging");
        let packages = temp.path().join("packages");
        fs::create_dir_all(&packages).unwrap();
        let _c1 = init_repo(&origin);
        let c2 = commit_file(&origin, "README.md", "v2\n", "v2");
        // Create a real shallow clone with depth=1 at c2, then advance origin to c3 and fetch (matching C4 /data/openpilot).
        output(
            git_command(temp.path())
                .args(["clone", "--depth=1", "--branch", "main", "--"])
                .arg(format!("file://{}", origin.display()))
                .arg(&root),
        )
        .unwrap();
        let c3 = commit_file(&origin, "README.md", "v3\n", "v3");
        // Also create an unrelated remote-tracking branch like C4's origin/ssikssik/feat-*.
        git(&origin, &["checkout", "-b", "other-feature", &c2]).unwrap();
        let other = commit_file(&origin, "OTHER.md", "side\n", "other-feature");
        git(&origin, &["checkout", "main"]).unwrap();
        git(
            &root,
            &[
                "fetch",
                "origin",
                "+refs/heads/main:refs/remotes/origin/main",
                "+refs/heads/other-feature:refs/remotes/origin/other-feature",
            ],
        )
        .unwrap();
        git(&root, &["repack", "-a", "-d"]).unwrap();
        // Plant an orphaned tmp_pack_* file like C4's stale 1.1 GB junk.
        let pack_dir = root.join(".git/objects/pack");
        let orphan = pack_dir.join("tmp_pack_stale99");
        fs::write(&orphan, b"stale-temp-pack-junk").unwrap();
        let real_pack = fs::read_dir(&pack_dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .find(|e| {
                e.file_name()
                    .to_str()
                    .is_some_and(|s| s.starts_with("pack-") && s.ends_with(".pack"))
            })
            .expect("expected real packfile")
            .path();
        let real_pack_ino = fs::metadata(&real_pack).unwrap().ino();

        let pkg = build_offline_package(&packages, &c3, "v3");
        prepare(
            StageOptions {
                root: root.clone(),
                source: None,
                target: "origin/main".into(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: Some(pkg),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap();

        let finalized = staging.join("finalized");
        assert_eq!(checkout_sha(&finalized).unwrap(), c3);
        assert!(finalized.join(".git/shallow").is_file());
        assert!(!finalized.join(".git/objects/pack/tmp_pack_stale99").exists());
        assert_eq!(
            git(&finalized, &["rev-parse", "refs/remotes/origin/other-feature"])
                .unwrap()
                .trim(),
            other
        );
        let cloned_pack = finalized
            .join(".git/objects/pack")
            .join(real_pack.file_name().unwrap());
        assert_eq!(
            fs::metadata(&cloned_pack).unwrap().ino(),
            real_pack_ino,
            "packfile should be hardlinked without pack-objects recompression"
        );
    }

    #[test]
    fn fallback_clone_skips_untransferred_remote_refs_and_fetches_untagged_target() {
        let temp = tempfile::tempdir().unwrap();
        let origin = temp.path().join("origin");
        let root = temp.path().join("openpilot");
        let staging = temp.path().join("safe_staging");
        let packages = temp.path().join("packages");
        fs::create_dir_all(&packages).unwrap();
        let _c1 = init_repo(&origin);
        let c2 = commit_file(&origin, "README.md", "v2\n", "v2");
        output(
            git_command(temp.path())
                .args(["clone", "--depth=1", "--branch", "main", "--"])
                .arg(format!("file://{}", origin.display()))
                .arg(&root),
        )
        .unwrap();
        let c3 = commit_file(&origin, "README.md", "v3\n", "v3");
        git(&origin, &["checkout", "-b", "other-feature", &c2]).unwrap();
        let other = commit_file(&origin, "OTHER.md", "side\n", "other-feature");
        git(&origin, &["checkout", "main"]).unwrap();
        git(
            &root,
            &[
                "fetch",
                "origin",
                "+refs/heads/main:refs/remotes/origin/main",
                "+refs/heads/other-feature:refs/remotes/origin/other-feature",
            ],
        )
        .unwrap();
        assert_eq!(
            git(&root, &["rev-parse", "refs/remotes/origin/other-feature"])
                .unwrap()
                .trim(),
            other
        );
        // Force fallback to `git clone` by adding an empty alternates file (valid to git).
        fs::create_dir_all(root.join(".git/objects/info")).unwrap();
        fs::write(root.join(".git/objects/info/alternates"), "").unwrap();

        let pkg = build_offline_package(&packages, &c3, "v3");
        prepare(
            StageOptions {
                root: root.clone(),
                source: None,
                target: "origin/main".into(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: Some(pkg),
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NoDownload,
        )
        .unwrap();

        let finalized = staging.join("finalized");
        assert_eq!(checkout_sha(&finalized).unwrap(), c3);
        assert_eq!(
            git(&finalized, &["rev-parse", "refs/remotes/origin/main"])
                .unwrap()
                .trim(),
            c3
        );
    }

    struct NotFoundDownload;
    impl crate::Download for NotFoundDownload {
        fn download(&self, url: &str, _destination: &Path, _max_bytes: u64) -> Result<()> {
            Err(crate::Error::NotFound(url.to_owned()))
        }
    }

    #[test]
    fn http_404_release_falls_back_to_staged_on_device_build_and_activates() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let source = temp.path().join("source");
        let staging = temp.path().join("safe_staging");
        let packages = temp.path().join("packages");
        fs::create_dir_all(&packages).unwrap();

        let _v0 = init_repo(&root);
        fs::create_dir_all(root.join("rust/tools")).unwrap();
        fs::write(root.join(DEVICE_BUILD_SCRIPT), "#!/usr/bin/env bash\nexit 0\n").unwrap();
        git(&root, &["add", "-A"]).unwrap();
        git(&root, &["commit", "-m", "add device build script"]).unwrap();
        let v1 = checkout_sha(&root).unwrap();
        let pkg_v1 = build_offline_package(&packages, &v1, "v1");
        crate::run(
            &Options {
                root: root.clone(),
                check: false,
                offline: Some(pkg_v1),
                reuse_roots: Vec::new(),
                reserve_bytes: 0,
            },
            &NoDownload,
        )
        .unwrap();
        for rel in identity::PANDA_FIRMWARE_ASSETS {
            let path = root.join(rel);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(&path, format!("fw-{rel}")).unwrap();
        }

        output(
            git_command(temp.path())
                .args(["clone", "--no-hardlinks", "--dissociate", "--"])
                .arg(&root)
                .arg(&source),
        )
        .unwrap();
        git(&source, &["config", "user.name", "Test"]).unwrap();
        git(&source, &["config", "user.email", "test@example.com"]).unwrap();
        git(&source, &["config", "commit.gpgsign", "false"]).unwrap();
        let v2 = commit_file(&source, "README.md", "v2\n", "v2");

        // HTTP 404 (CI release not yet published) must refuse staging by default instead
        // of silently falling back to an on-device Rust build.
        let err = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v2.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &NotFoundDownload,
        )
        .unwrap_err();
        assert!(
            matches!(err, crate::Error::NotFound(_)),
            "expected NotFound error when prebuilt release is missing, got: {err:?}"
        );
        assert!(!staging.join("finalized").exists());

        // Explicit --device-build still stages an on-device build checkout cleanly
        // AND preserves all 6 Panda firmware artifacts required by pandad.
        let staged = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v2.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: true,
            },
            &NotFoundDownload,
        )
        .unwrap();
        assert_eq!(staged, v2);
        let finalized = staging.join("finalized");
        let ready = read_ready(&finalized).unwrap();
        assert!(ready.device_build);
        assert_eq!(
            fs::read_to_string(finalized.join(DEVICE_BUILD_PENDING))
                .unwrap()
                .trim(),
            v2
        );
        assert!(finalized.join("rust/bin/openpilot-launch").is_file());
        for rel in identity::PANDA_FIRMWARE_ASSETS {
            assert_eq!(
                fs::read_to_string(finalized.join(rel)).unwrap(),
                format!("fw-{rel}")
            );
        }

        // If a Panda firmware artifact is missing from finalized, activate must reject it without touching root.
        fs::remove_file(finalized.join("panda/board/obj/panda.bin.signed")).unwrap();
        let params = temp.path().join("params");
        assert!(!activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v1);

        // Re-stage v2 cleanly with explicit --device-build and verify boot activation swaps it into root.
        let staged = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v2.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: true,
            },
            &NotFoundDownload,
        )
        .unwrap();
        assert_eq!(staged, v2);
        assert!(activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v2);
        assert_eq!(
            fs::read_to_string(root.join(DEVICE_BUILD_PENDING))
                .unwrap()
                .trim(),
            v2
        );
        for rel in identity::PANDA_FIRMWARE_ASSETS {
            assert_eq!(
                fs::read_to_string(root.join(rel)).unwrap(),
                format!("fw-{rel}")
            );
        }

        // Active runtime missing Panda firmware must refuse on-device build even for README-only updates.
        let saved_fw = fs::read(root.join("panda/board/obj/panda.bin.signed")).unwrap();
        fs::remove_file(root.join("panda/board/obj/panda.bin.signed")).unwrap();
        let v3 = commit_file(&source, "README.md", "v3\n", "v3");
        let err = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v3,
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: true,
            },
            &NotFoundDownload,
        )
        .unwrap_err();
        assert!(
            err.to_string().contains("active runtime lacks required Panda firmware"),
            "{err}"
        );
        fs::write(root.join("panda/board/obj/panda.bin.signed"), &saved_fw).unwrap();

        // A target modifying Panda firmware / safety sources must refuse on-device build.
        fs::create_dir_all(source.join("panda/board")).unwrap();
        let v4 = commit_file(&source, "panda/board/main.c", "// changed\n", "panda change");
        let err = prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source),
                target: v4,
                staging: Some(staging),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: true,
            },
            &NotFoundDownload,
        )
        .unwrap_err();
        assert!(err.to_string().contains("Panda firmware sources"), "{err}");
    }

    #[allow(clippy::too_many_arguments)]
    fn publish_v3_release(
        dl: &mut MapDownload,
        sha: &str,
        companions_tag: &str,
        metadata_tag: &str,
        extra_bins: &[String],
        bin_tag_for: impl Fn(&str) -> String,
        pool_for: impl Fn(&str) -> String,
        dbc_content: &[u8],
        lib_content: &[u8],
    ) {
        use sha2::{Digest, Sha256};

        let mut comp_regulars = vec![
            (
                "rust/bin/usbgpu-assets/model.bin".to_owned(),
                b"gpu-shared-model-bytes".to_vec(),
                0o644_u32,
            ),
            (
                "rust/bin/lib/libfoo.so.1.0".to_owned(),
                lib_content.to_vec(),
                0o644_u32,
            ),
        ];
        comp_regulars.sort_by(|a, b| a.0.cmp(&b.0));
        let comp_symlinks = vec![(
            "rust/bin/lib/libfoo.so.1".to_owned(),
            "libfoo.so.1.0".to_owned(),
        )];
        let (comp_gz, comp_unpacked) = build_tar_gz(&comp_regulars, &comp_symlinks);
        let comp_name = format!("{companions_tag}-aarch64.tar.gz");
        let comp_sha = format!("{:x}", Sha256::digest(&comp_gz));

        let mut bin_regulars = Vec::new();
        let mut delta_files = std::collections::BTreeMap::new();
        let mut bins_unpacked = 0_u64;
        let all_names: Vec<String> = identity::REQUIRED
            .iter()
            .map(|s| (*s).to_owned())
            .chain(extra_bins.iter().cloned())
            .collect();
        for name in &all_names {
            let rel = format!("rust/bin/{name}");
            let mut data = valid_aarch64_elf(format!("{}-{name}", bin_tag_for(name)).as_bytes());
            for i in 0..256_u32 {
                data.extend_from_slice(
                    &(i.wrapping_mul(2654435761) ^ (name.len() as u32)).to_le_bytes(),
                );
            }
            let sha256 = format!("{:x}", Sha256::digest(&data));
            let gz = gzip_bytes(&data);
            let gz_sha256 = format!("{:x}", Sha256::digest(&gz));
            let pool_tag = pool_for(name);
            let asset = format!("bin-{name}-{}.gz", &sha256[..16]);
            dl.put(
                format!(
                    "https://github.com/ssikssik/ssikssik-pilot/releases/download/{pool_tag}/{asset}"
                ),
                gz.clone(),
            );
            bins_unpacked += data.len() as u64;
            delta_files.insert(
                PathBuf::from(&rel),
                identity::DeltaAssetV3 {
                    release_tag: Some(pool_tag),
                    asset,
                    sha256,
                    gz_sha256,
                    gz_bytes: gz.len() as u64,
                    bytes: data.len() as u64,
                    executable: true,
                },
            );
            bin_regulars.push((rel, data, 0o755_u32));
        }

        let meta_regulars = vec![(
            "rust/bin/radarcan-dbc/hyundai.dbc".to_owned(),
            dbc_content.to_vec(),
            0o644_u32,
        )];
        let (meta_gz, meta_unpacked) = build_tar_gz(&meta_regulars, &[]);
        let meta_name = format!(
            "openpilot-metadata-{}-aarch64.tar.gz",
            metadata_tag.trim_start_matches("runtime-metadata-")
        );
        let meta_sha = format!("{:x}", Sha256::digest(&meta_gz));

        let mut manifest_files = Vec::new();
        for (path, data, mode) in comp_regulars
            .iter()
            .chain(bin_regulars.iter())
            .chain(meta_regulars.iter())
        {
            manifest_files.push(serde_json::json!({
                "path": path,
                "sha256": format!("{:x}", Sha256::digest(data)),
                "executable": (mode & 0o111) != 0,
            }));
        }
        manifest_files.push(serde_json::json!({
            "path": "rust/bin/lib/libfoo.so.1",
            "sha256": format!("{:x}", Sha256::digest(lib_content)),
            "executable": false,
        }));
        let manifest_bytes = serde_json::to_vec(&serde_json::json!({
            "schema": 1,
            "source_commit": sha,
            "agnos_version": "20.8",
            "files": manifest_files,
        }))
        .unwrap();
        let manifest_sha256 = format!("{:x}", Sha256::digest(&manifest_bytes));
        let unpacked_bytes = comp_unpacked + bins_unpacked + meta_unpacked;

        let descriptor = identity::Descriptor::V3(identity::DescriptorV3 {
            schema: 3,
            source_commit: sha.to_owned(),
            architecture: "aarch64".into(),
            agnos_version: "20.8".into(),
            manifest_sha256,
            manifest_bytes: manifest_bytes.len() as u64,
            unpacked_bytes,
            bundles: identity::BundlesV3 {
                companions: identity::BundleArchive {
                    release_tag: companions_tag.to_owned(),
                    name: comp_name.clone(),
                    sha256: comp_sha,
                    bytes: comp_gz.len() as u64,
                    unpacked_bytes: comp_unpacked,
                },
                binaries: None,
                metadata: Some(identity::BundleArchive {
                    release_tag: metadata_tag.to_owned(),
                    name: meta_name.clone(),
                    sha256: meta_sha,
                    bytes: meta_gz.len() as u64,
                    unpacked_bytes: meta_unpacked,
                }),
            },
            delta_files,
        });
        let base = format!(
            "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-{sha}"
        );
        dl.put(
            format!("https://github.com/ssikssik/ssikssik-pilot/releases/download/{companions_tag}/{comp_name}"),
            comp_gz,
        );
        dl.put(
            format!("https://github.com/ssikssik/ssikssik-pilot/releases/download/{metadata_tag}/{meta_name}"),
            meta_gz,
        );
        dl.put(format!("{base}/runtime-manifest.json"), manifest_bytes);
        dl.put(
            format!("{base}/runtime-release.json"),
            serde_json::to_vec(&descriptor).unwrap(),
        );
    }

    #[test]
    fn split_companions_restart_reuses_verified_parts_and_rejects_tampering() {
        use sha2::{Digest, Sha256};
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let sha = init_repo(&root);
        let tag = "runtime-companions-1111222233334444";
        let base = "https://github.com/ssikssik/ssikssik-pilot/releases/download";
        let lib = valid_aarch64_elf(b"libfoo-v3");
        let mut dl = MapDownload::new();
        publish_v3_release(
            &mut dl, &sha, tag, "runtime-metadata-aaaa1111bbbb2222", &[],
            |_| "v1".into(), |_| "runtime-bins-v1".into(), b"BO_ 100 MSG: 8 V3\n", &lib,
        );
        let model = "rust/bin/usbgpu-assets/model.bin";
        let mut parts = vec![];
        for (i, (file, bytes, links)) in [
            (model, b"gpu-shared-model-bytes".to_vec(), vec![]),
            ("rust/bin/lib/libfoo.so.1.0", lib,
             vec![("rust/bin/lib/libfoo.so.1".into(), "libfoo.so.1.0".into())]),
        ].into_iter().enumerate() {
            let (data, size) = build_tar_gz(&[(file.into(), bytes, 0o644)], &links);
            let name = format!("part-{i}.tar.gz");
            parts.push(serde_json::json!({
                "path": (i == 0).then_some(file),
                "bundle": {"release_tag": tag, "name": name, "bytes": data.len(),
                           "sha256": format!("{:x}", Sha256::digest(&data)), "unpacked_bytes": size}
            }));
            dl.put(format!("{base}/{tag}/{name}"), data);
        }
        let index = serde_json::to_vec(&parts).unwrap();
        let key = format!("{base}/runtime-{sha}/runtime-release.json");
        let mut descriptor: serde_json::Value = serde_json::from_slice(&dl.assets[&key]).unwrap();
        descriptor["bundles"]["companions"]["name"] =
            format!("openpilot-split-{:x}.tar.gz", Sha256::digest(&index)).into();
        dl.put(key, serde_json::to_vec(&descriptor).unwrap());
        let options = Options {root: root.clone(), check: false, offline: None,
                               reuse_roots: vec![], reserve_bytes: 0};
        let index_url = format!("{base}/{tag}/parts.json");
        dl.put(&index_url, b"[]".to_vec());
        assert!(crate::run(&options, &dl).unwrap_err().to_string().contains("index SHA-256"));
        dl.put(index_url, index);
        let last = format!("{base}/{tag}/part-1.tar.gz");
        let good = dl.assets.insert(last.clone(), b"bad".to_vec()).unwrap();
        assert!(crate::run(&options, &dl).unwrap_err().to_string().contains("companion bytes"));
        assert!(!root.join("rust/.runtime-active").exists());
        dl.take_requested();
        dl.put(last, good);
        crate::run(&options, &dl).unwrap();
        assert!(!dl.take_requested().iter().any(|url| url.ends_with("part-0.tar.gz")));
        assert!(!root.join("rust/.runtime-packages/.companion-cache").exists());
    }

    #[test]
    fn schema_v3_cas_pool_fresh_install_over_24_bins_and_incremental_reuse() {
        use std::os::unix::fs::MetadataExt;

        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let source = temp.path().join("source");
        let staging = temp.path().join("safe_staging");
        let params = temp.path().join("params");
        fs::create_dir_all(&params).unwrap();

        let v1 = init_repo(&root);
        output(
            git_command(temp.path())
                .args(["clone", "--no-hardlinks", "--dissociate", "--"])
                .arg(&root)
                .arg(&source),
        )
        .unwrap();
        git(&source, &["config", "user.name", "Test"]).unwrap();
        git(&source, &["config", "user.email", "test@example.com"]).unwrap();
        git(&source, &["config", "commit.gpgsign", "false"]).unwrap();

        // 16 REQUIRED + 14 extra = 30 binaries (> old DELTA_MAX_FILES = 24), split across two CAS pools.
        let extra_bins: Vec<String> = (0..14).map(|i| format!("openpilot-extra-{i:02}")).collect();
        let lib_elf = valid_aarch64_elf(b"libfoo-v3");
        let mut dl = MapDownload::new();
        publish_v3_release(
            &mut dl,
            &v1,
            "runtime-companions-1111222233334444",
            "runtime-metadata-aaaa1111bbbb2222",
            &extra_bins,
            |_| "v1".into(),
            |name| {
                if name.starts_with("openpilot-extra-") {
                    "runtime-bins-v2".into()
                } else {
                    "runtime-bins-v1".into()
                }
            },
            b"BO_ 100 MSG: 8 V3\n",
            &lib_elf,
        );

        // 1. Fresh install on v1 with no monolithic binaries bundle downloads all 30 deltas from CAS pools.
        crate::run(
            &crate::Options {
                root: root.clone(),
                check: false,
                offline: None,
                reuse_roots: Vec::new(),
                reserve_bytes: 0,
            },
            &dl,
        )
        .unwrap();
        let reqs_v1 = dl.take_requested();
        assert!(!reqs_v1.iter().any(|u| u.contains("openpilot-binaries-")));
        assert!(reqs_v1.iter().any(|u| u.contains("/runtime-companions-1111222233334444/")));
        assert!(reqs_v1.iter().any(|u| u.contains("/runtime-metadata-aaaa1111bbbb2222/")));
        assert!(reqs_v1.iter().any(|u| u.contains("/runtime-bins-v1/bin-openpilot-manager-")));
        assert!(reqs_v1.iter().any(|u| u.contains("/runtime-bins-v2/bin-openpilot-extra-00-")));
        // release + manifest + companions + metadata + 30 deltas = 34 assets
        assert_eq!(reqs_v1.len(), 34, "unexpected v1 requests: {reqs_v1:?}");

        let shared_ino = fs::metadata(root.join("rust/bin/usbgpu-assets/model.bin"))
            .unwrap()
            .ino();
        let unchanged_bin_ino = fs::metadata(root.join("rust/bin/openpilot-manager"))
            .unwrap()
            .ino();

        // 2. v2 updates ONLY openpilot-ssikssik-server in runtime-bins-v2: downloads ONLY 3 assets!
        let v2 = commit_file(&source, "README.md", "v2\n", "v2");
        publish_v3_release(
            &mut dl,
            &v2,
            "runtime-companions-1111222233334444",
            "runtime-metadata-aaaa1111bbbb2222",
            &extra_bins,
            |name| {
                if name == "openpilot-ssikssik-server" {
                    "v2".into()
                } else {
                    "v1".into()
                }
            },
            |name| {
                if name == "openpilot-ssikssik-server" || name.starts_with("openpilot-extra-") {
                    "runtime-bins-v2".into()
                } else {
                    "runtime-bins-v1".into()
                }
            },
            b"BO_ 100 MSG: 8 V3\n",
            &lib_elf,
        );
        prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source.clone()),
                target: v2.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &dl,
        )
        .unwrap();
        let reqs_v2 = dl.take_requested();
        assert_eq!(reqs_v2.len(), 3, "expected release+manifest+1 delta, got {reqs_v2:?}");
        assert!(reqs_v2[2].contains("/runtime-bins-v2/bin-openpilot-ssikssik-server-"));
        assert!(activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v2);
        assert_eq!(
            fs::metadata(root.join("rust/bin/usbgpu-assets/model.bin"))
                .unwrap()
                .ino(),
            shared_ino
        );
        assert_eq!(
            fs::metadata(root.join("rust/bin/openpilot-manager"))
                .unwrap()
                .ino(),
            unchanged_bin_ino
        );

        // 3. v3 updates ONLY metadata (content-addressed new tag): downloads ONLY release+manifest+metadata!
        let v3 = commit_file(&source, "README.md", "v3\n", "v3");
        publish_v3_release(
            &mut dl,
            &v3,
            "runtime-companions-1111222233334444",
            "runtime-metadata-cccc3333dddd4444",
            &extra_bins,
            |name| {
                if name == "openpilot-ssikssik-server" {
                    "v2".into()
                } else {
                    "v1".into()
                }
            },
            |name| {
                if name == "openpilot-ssikssik-server" || name.starts_with("openpilot-extra-") {
                    "runtime-bins-v2".into()
                } else {
                    "runtime-bins-v1".into()
                }
            },
            b"BO_ 100 MSG: 8 V3_UPDATED\n",
            &lib_elf,
        );
        prepare(
            StageOptions {
                root: root.clone(),
                source: Some(source),
                target: v3.clone(),
                staging: Some(staging.clone()),
                _params: None,
                branch: Some("main".into()),
                detach: false,
                ff_only: true,
                offline: None,
                reuse_roots: Vec::new(),
                reserve: 0,
                device_build: false,
            },
            &dl,
        )
        .unwrap();
        let reqs_v3 = dl.take_requested();
        assert_eq!(reqs_v3.len(), 3, "expected release+manifest+metadata, got {reqs_v3:?}");
        assert!(reqs_v3[2].contains("/runtime-metadata-cccc3333dddd4444/"));
        assert!(activate(&root, &staging, &params).unwrap());
        assert_eq!(checkout_sha(&root).unwrap(), v3);
    }

    fn noise(seed: u32, len: usize) -> Vec<u8> {
        let mut x = seed | 1;
        (0..len)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                (x >> 8) as u8
            })
            .collect()
    }

    /// Replace one release executable, keeping manifest and descriptor consistent.
    fn replace_v3_binary(dl: &mut MapDownload, sha: &str, name: &str, data: &[u8]) -> String {
        use sha2::{Digest, Sha256};
        let base = format!(
            "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-{sha}"
        );
        let release = format!("{base}/runtime-release.json");
        let manifest_url = format!("{base}/runtime-manifest.json");
        let rel = format!("rust/bin/{name}");
        let digest = format!("{:x}", Sha256::digest(data));
        let gz = gzip_bytes(data);
        let mut manifest: serde_json::Value =
            serde_json::from_slice(&dl.assets[&manifest_url]).unwrap();
        for file in manifest["files"].as_array_mut().unwrap() {
            if file["path"] == rel.as_str() {
                file["sha256"] = digest.clone().into();
            }
        }
        let manifest = serde_json::to_vec(&manifest).unwrap();
        let mut descriptor: serde_json::Value =
            serde_json::from_slice(&dl.assets[&release]).unwrap();
        descriptor["manifest_sha256"] = format!("{:x}", Sha256::digest(&manifest)).into();
        descriptor["manifest_bytes"] = manifest.len().into();
        let delta = &mut descriptor["delta_files"][&rel];
        let old = delta["bytes"].as_u64().unwrap();
        let asset = format!("bin-{name}-{}.gz", &digest[..16]);
        delta["asset"] = asset.clone().into();
        delta["sha256"] = digest.clone().into();
        delta["gz_sha256"] = format!("{:x}", Sha256::digest(&gz)).into();
        delta["gz_bytes"] = gz.len().into();
        delta["bytes"] = data.len().into();
        descriptor["unpacked_bytes"] =
            (descriptor["unpacked_bytes"].as_u64().unwrap() - old + data.len() as u64).into();
        dl.put(manifest_url, manifest);
        dl.put(release, serde_json::to_vec(&descriptor).unwrap());
        dl.put(
            format!(
                "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-bins-v1/{asset}"
            ),
            gz,
        );
        digest
    }

    #[test]
    fn schema_v3_downloads_identical_binary_aliases_once() {
        use std::os::unix::fs::MetadataExt;

        let root = tempfile::tempdir().unwrap();
        let sha = init_repo(root.path());
        let mut dl = MapDownload::new();
        let legacy = "openpilot-carrot-server";
        let current = "openpilot-ssikssik-server";
        publish_v3_release(
            &mut dl,
            &sha,
            "runtime-companions-1111",
            "runtime-metadata-2222",
            &[legacy.to_owned()],
            |_| "v1".into(),
            |_| "runtime-bins-v1".into(),
            b"dbc",
            &valid_aarch64_elf(b"lib"),
        );
        for name in [legacy, current] {
            replace_v3_binary(&mut dl, &sha, name, &valid_aarch64_elf(b"same"));
        }
        crate::run(
            &crate::Options {
                root: root.path().to_owned(),
                check: false,
                offline: None,
                reuse_roots: vec![],
                reserve_bytes: 0,
            },
            &dl,
        )
        .unwrap();
        let requests = dl.take_requested();
        assert_eq!(
            requests
                .iter()
                .filter(|url| url.contains("-server-"))
                .count(),
            1
        );
        let inode = |name| {
            fs::metadata(root.path().join("rust/bin").join(name))
                .unwrap()
                .ino()
        };
        assert_eq!(inode(current), inode(legacy));
        crate::check_installed(root.path(), &sha).unwrap();
    }

    #[test]
    fn schema_v3_compact_update_checks_firmware_and_recovers_with_full_metadata() {
        use sha2::{Digest, Sha256};
        let hash = |data: &[u8]| format!("{:x}", Sha256::digest(data));
        let sha = "a".repeat(40);
        let base =
            format!("https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-{sha}");
        let mut dl = MapDownload::new();
        let dbc = "rust/bin/radarcan-dbc/hyundai.dbc";
        let dbc_data: Vec<_> = (0..=255).collect();
        publish_v3_release(
            &mut dl,
            &sha,
            "runtime-companions-1111",
            "runtime-metadata-2222",
            &[],
            |_| "v1".into(),
            |_| "runtime-bins-v1".into(),
            &dbc_data,
            &valid_aarch64_elf(b"lib"),
        );
        let mut descriptor: identity::DescriptorV3 =
            serde_json::from_slice(&dl.assets[&format!("{base}/runtime-release.json")]).unwrap();
        let manifest_url = format!("{base}/runtime-manifest.json");
        let mut manifest: serde_json::Value =
            serde_json::from_slice(&dl.assets[&manifest_url]).unwrap();
        let mut files = Vec::new();
        for path in identity::PANDA_FIRMWARE_ASSETS {
            let data = path.as_bytes().to_vec();
            manifest["files"]
                .as_array_mut()
                .unwrap()
                .push(serde_json::json!({
                    "path": path, "executable": false, "sha256": hash(&data),
                }));
            files.push((path.to_owned(), data, 0o644));
        }
        let mut raw = serde_json::to_vec(&manifest).unwrap();
        raw.resize(70_000, b' ');
        descriptor.manifest_sha256 = hash(&raw);
        descriptor.manifest_bytes = raw.len() as u64;
        dl.put(&manifest_url, raw.clone());
        let mut full = files.clone();
        full.push((dbc.into(), dbc_data.clone(), 0o644));
        let (body, unpacked) = build_tar_gz(&full, &[]);
        let bundle = descriptor.bundles.metadata.as_mut().unwrap();
        descriptor.unpacked_bytes += unpacked - bundle.unpacked_bytes;
        bundle.sha256 = hash(&body);
        bundle.bytes = body.len() as u64;
        bundle.unpacked_bytes = unpacked;
        let full_url = bundle.url();
        dl.put(&full_url, body);
        descriptor.validate(&sha).unwrap();
        let panda_url = format!("{base}/runtime-patch-panda.tar.gz");
        let compact_url = format!("{base}/runtime-patch-info.gz");
        let index_url = format!("{base}/runtime-patches.json");
        for case in [
            "valid",
            "mixed",
            "tracked",
            "legacy",
            "bad gzip",
            "wrong manifest",
            "wrong index",
            "oversized index",
            "wrong commit",
            "missing part",
            "bad download",
            "wrong file",
            "incomplete",
            "oversized",
        ] {
            let temp = tempfile::tempdir().unwrap();
            let prior = temp.path().join("prior");
            fs::create_dir_all(prior.join("rust/bin/radarcan-dbc")).unwrap();
            let checkout_dbc = prior.join("opendbc_repo/opendbc/dbc/hyundai.dbc");
            if matches!(case, "mixed" | "tracked") {
                fs::create_dir_all(checkout_dbc.parent().unwrap()).unwrap();
                let bytes = if case == "tracked" {
                    &dbc_data[..]
                } else {
                    b"wrong"
                };
                fs::write(&checkout_dbc, bytes).unwrap();
            } else {
                fs::write(prior.join(dbc), &dbc_data).unwrap();
            }
            let mut subset = files.clone();
            if case == "wrong file" {
                subset[5].1[0] ^= 1;
            }
            if case == "incomplete" {
                subset.pop();
            }
            let (mut body, unpacked) = build_tar_gz(&subset, &[]);
            let mut index = serde_json::json!({
                "schema": 1, "source_commit": sha, "bases": [],
                "panda": {"name": "runtime-patch-panda.tar.gz", "release_tag": format!("runtime-{sha}"),
                          "bytes": body.len(), "sha256": hash(&body), "unpacked_bytes": unpacked},
            });
            if case == "wrong commit" {
                index["panda"]["release_tag"] = "runtime-other".into();
            }
            if case == "wrong index" {
                index["source_commit"] = "b".repeat(40).into();
            }
            if case == "oversized" {
                index["panda"]["unpacked_bytes"] = (5_u64 * 1024 * 1024).into();
            }
            if case == "bad download" {
                body[0] ^= 1;
            }
            dl.assets.remove(&panda_url);
            if case != "missing part" {
                dl.put(&panda_url, body);
            }
            let mut info = raw.clone();
            if case == "wrong manifest" {
                info[0] ^= 1;
            }
            info.extend(serde_json::to_vec(&index).unwrap());
            if case == "oversized index" {
                info.resize(raw.len() + identity::MAX_JSON_BYTES as usize + 1, b' ');
            }
            let mut compressed = gzip_bytes(&info);
            if case == "bad gzip" {
                compressed.pop();
            }
            dl.assets.remove(&compact_url);
            if case != "legacy" {
                dl.put(&compact_url, compressed);
            }
            let stage = temp.path().canonicalize().unwrap().join("stage");
            fs::create_dir(&stage).unwrap();
            fs::write(
                stage.join(".runtime-release.json"),
                serde_json::to_vec(&descriptor).unwrap(),
            )
            .unwrap();
            crate::install_v3(
                temp.path(),
                temp.path(),
                &stage,
                &base,
                &sha,
                &descriptor,
                &[prior],
                0,
                &dl,
            )
            .unwrap_or_else(|error| panic!("{case}: {error}"));
            if case == "tracked" {
                fs::write(checkout_dbc, b"local edit").unwrap();
            }
            identity::verify_generation(&stage, &identity::Descriptor::V3(descriptor.clone()))
                .unwrap();
            let requests = dl.take_requested();
            let fallback = matches!(
                case,
                "legacy" | "bad gzip" | "wrong manifest" | "wrong index" | "oversized index"
            );
            assert_eq!(requests.contains(&manifest_url), fallback, "{case}");
            assert_eq!(requests.contains(&index_url), fallback, "{case}");
            assert_eq!(
                requests.contains(&full_url),
                !matches!(case, "valid" | "tracked"),
                "{case}"
            );
            assert_eq!(
                requests.contains(&panda_url),
                !fallback && !matches!(case, "mixed" | "wrong commit" | "oversized"),
                "{case}"
            );
        }
    }

    #[test]
    fn schema_v3_patches_changed_binaries_and_falls_back_to_complete_files() {
        use sha2::{Digest, Sha256};
        let make_patch = |old: &[u8], new: &[u8]| {
            let mut encoder =
                zstd::stream::write::Encoder::with_ref_prefix(Vec::new(), 3, old).unwrap();
            encoder.window_log(24).unwrap();
            encoder.write_all(new).unwrap();
            encoder.finish().unwrap()
        };
        let (server, ui) = ("openpilot-ssikssik-server", "openpilot-manager");
        // valid / no index / damaged part / patch for another result / other base only
        for case in ["ok", "missing", "damaged", "wrong", "other-base"] {
            let temp = tempfile::tempdir().unwrap();
            let root = temp.path().join("openpilot");
            let source = temp.path().join("source");
            let staging = temp.path().join("safe_staging");
            let params = temp.path().join("params");
            fs::create_dir_all(&params).unwrap();
            let v1 = init_repo(&root);
            output(
                git_command(temp.path())
                    .args(["clone", "--no-hardlinks", "--dissociate", "--"])
                    .arg(&root)
                    .arg(&source),
            )
            .unwrap();
            git(&source, &["config", "user.name", "Test"]).unwrap();
            git(&source, &["config", "user.email", "test@example.com"]).unwrap();
            git(&source, &["config", "commit.gpgsign", "false"]).unwrap();
            let v2 = commit_file(&source, "README.md", "v2\n", "v2");
            let lib = valid_aarch64_elf(b"libfoo-v3");
            let mut dl = MapDownload::new();
            for sha in [&v1, &v2] {
                publish_v3_release(
                    &mut dl,
                    sha,
                    "runtime-companions-1111222233334444",
                    "runtime-metadata-aaaa1111bbbb2222",
                    &[],
                    |_| "v1".into(),
                    |_| "runtime-bins-v1".into(),
                    b"BO_ 100 MSG: 8 V3\n",
                    &lib,
                );
            }
            let old = |tag: &[u8], seed| {
                let mut data = valid_aarch64_elf(tag);
                data.extend(noise(seed, 900_000));
                data
            };
            let new = |old: &[u8]| {
                let mut data = old.to_vec();
                data.splice(500_000..500_000, *b"inserted setting");
                data[200] ^= 1;
                data
            };
            let (old_server, old_ui) = (old(b"server", 7), old(b"ui", 99));
            let (new_server, new_ui) = (new(&old_server), new(&old_ui));
            let a1 = replace_v3_binary(&mut dl, &v1, server, &old_server);
            let b1 = replace_v3_binary(&mut dl, &v1, ui, &old_ui);
            let a2 = replace_v3_binary(&mut dl, &v2, server, &new_server);
            let b2 = replace_v3_binary(&mut dl, &v2, ui, &new_ui);

            let first = make_patch(&old_server, &new_server);
            let second = match case {
                "wrong" => make_patch(&old_ui, &old_server),
                _ => make_patch(&old_ui, &new_ui),
            };
            let mut part = first.clone();
            part.extend(&second);
            let index = serde_json::json!({
                "schema": 1, "source_commit": v2, "bases": [{
                    "base_commit": v1,
                    "parts": [{
                        "name": "runtime-patch-0-0.bin",
                        "sha256": format!("{:x}", Sha256::digest(&part)),
                        "bytes": part.len(),
                        "patches": [
                            {"base_sha256": if case == "other-base" { "0".repeat(64) } else { a1 },
                             "sha256": a2, "offset": 0, "bytes": first.len()},
                            {"base_sha256": if case == "other-base" { "0".repeat(64) } else { b1 },
                             "sha256": b2, "offset": first.len(), "bytes": second.len()},
                        ],
                    }],
                }],
            });
            let base = format!(
                "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-{v2}"
            );
            if case == "damaged" {
                part[10] ^= 1;
            }
            dl.put(format!("{base}/runtime-patch-0-0.bin"), part.clone());
            if case != "missing" {
                dl.put(
                    format!("{base}/runtime-patches.json"),
                    serde_json::to_vec(&index).unwrap(),
                );
            }

            crate::run(
                &crate::Options {
                    root: root.clone(),
                    check: false,
                    offline: None,
                    reuse_roots: Vec::new(),
                    reserve_bytes: 0,
                },
                &dl,
            )
            .unwrap();
            // Nothing is installed yet, so a first install never asks for patches.
            assert!(!dl.take_requested().iter().any(|u| u.contains("patch")));
            prepare(
                StageOptions {
                    root: root.clone(),
                    source: Some(source),
                    target: v2.clone(),
                    staging: Some(staging.clone()),
                    _params: None,
                    branch: Some("main".into()),
                    detach: false,
                    ff_only: true,
                    offline: None,
                    reuse_roots: Vec::new(),
                    reserve: 0,
                    device_build: false,
                },
                &dl,
            )
            .unwrap();
            let requests = dl.take_requested();
            let full = requests.iter().filter(|u| u.contains("/bin-")).count();
            let expected = match case {
                "ok" => 0,
                "wrong" => 1,
                _ => 2,
            };
            assert_eq!(full, expected, "{case}: {requests:?}");
            if case == "ok" {
                assert!(part.len() < 20_000, "{}", part.len());
            }
            assert!(activate(&root, &staging, &params).unwrap());
            assert_eq!(checkout_sha(&root).unwrap(), v2);
            let bin = root.join("rust/bin");
            assert_eq!(fs::read(bin.join(server)).unwrap(), new_server, "{case}");
            assert_eq!(fs::read(bin.join(ui)).unwrap(), new_ui, "{case}");
        }
    }

    #[test]
    fn schema_v3_rejects_invalid_release_tag_missing_delta_and_tampered_cas_asset() {
        let sha = "a".repeat(40);
        let hex64 = "b".repeat(64);
        let base_comp = identity::BundleArchive {
            release_tag: "runtime-companions-1111222233334444".into(),
            name: "openpilot-companions-1111222233334444-aarch64.tar.gz".into(),
            sha256: hex64.clone(),
            bytes: 100,
            unpacked_bytes: 200,
        };

        // 1. Missing binaries bundle with empty delta_files is rejected.
        let empty_v3 = identity::DescriptorV3 {
            schema: 3,
            source_commit: sha.clone(),
            architecture: "aarch64".into(),
            agnos_version: "20.8".into(),
            manifest_sha256: hex64.clone(),
            manifest_bytes: 100,
            unpacked_bytes: 200,
            bundles: identity::BundlesV3 {
                companions: base_comp.clone(),
                binaries: None,
                metadata: None,
            },
            delta_files: std::collections::BTreeMap::new(),
        };
        assert!(empty_v3.validate(&sha).is_err());

        // 2. Non-runtime release_tag or path traversal in delta_files is rejected.
        for bad_tag in ["evil-tag", "runtime-../escape", "runtime-a/b"] {
            let mut deltas = std::collections::BTreeMap::new();
            deltas.insert(
                PathBuf::from("rust/bin/openpilot-launch"),
                identity::DeltaAssetV3 {
                    release_tag: Some(bad_tag.into()),
                    asset: "bin-openpilot-launch-0123456789abcdef.gz".into(),
                    sha256: hex64.clone(),
                    gz_sha256: hex64.clone(),
                    gz_bytes: 50,
                    bytes: 100,
                    executable: true,
                },
            );
            let bad_v3 = identity::DescriptorV3 {
                schema: 3,
                source_commit: sha.clone(),
                architecture: "aarch64".into(),
                agnos_version: "20.8".into(),
                manifest_sha256: hex64.clone(),
                manifest_bytes: 100,
                unpacked_bytes: 200,
                bundles: identity::BundlesV3 {
                    companions: base_comp.clone(),
                    binaries: None,
                    metadata: None,
                },
                delta_files: deltas,
            };
            assert!(bad_v3.validate(&sha).is_err(), "should reject {bad_tag}");
        }

        // 3. Tampered CAS asset during install fails cleanly without touching active root.
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let v1 = init_repo(&root);
        let lib_elf = valid_aarch64_elf(b"libfoo-tamper");
        let mut dl = MapDownload::new();
        publish_v3_release(
            &mut dl,
            &v1,
            "runtime-companions-1111222233334444",
            "runtime-metadata-aaaa1111bbbb2222",
            &[],
            |_| "v1".into(),
            |_| "runtime-bins-v1".into(),
            b"BO_ 100 MSG: 8 V3\n",
            &lib_elf,
        );
        // Corrupt one CAS delta asset in MockDownload.
        let target_url = dl
            .assets
            .keys()
            .find(|k| k.contains("/runtime-bins-v1/bin-openpilot-manager-"))
            .unwrap()
            .clone();
        if let Some(bytes) = dl.assets.get_mut(&target_url) {
            bytes[0] ^= 0xff;
        }
        let err = crate::run(
            &crate::Options {
                root: root.clone(),
                check: false,
                offline: None,
                reuse_roots: Vec::new(),
                reserve_bytes: 0,
            },
            &dl,
        )
        .unwrap_err();
        assert!(
            err.to_string().contains("delta asset bytes or SHA-256 mismatch"),
            "{err}"
        );
        assert!(!root.join("rust/runtime-manifest.json").exists());
    }

    #[test]
    fn require_fresh_start_exempts_only_owned_openpilot_spinner_child() {
        let dir = tempfile::tempdir().unwrap();
        let bin_dir = dir.path().join("rust/bin");
        fs::create_dir_all(&bin_dir).unwrap();
        let sleep_bin = ["/bin/sleep", "/usr/bin/sleep"]
            .into_iter()
            .map(Path::new)
            .find(|p| p.is_file())
            .expect("system sleep binary");

        // 1. Direct child named `openpilot-spinner` under `root`:
        //    rejected without exemption, accepted when explicitly exempted.
        let spinner_exe = bin_dir.join("openpilot-spinner");
        fs::copy(sleep_bin, &spinner_exe).unwrap();
        let mut spinner = Command::new(&spinner_exe).arg("30").spawn().unwrap();
        let spinner_pid = spinner.id();
        let err = require_fresh_start(dir.path(), None).unwrap_err();
        assert!(
            err.to_string().contains("live old runtime owner"),
            "unexempted spinner must fail: {err}"
        );
        require_fresh_start(dir.path(), Some(spinner_pid))
            .expect("direct child openpilot-spinner must be exempted when passed");
        let _ = spinner.kill();
        let _ = spinner.wait();

        // 2. Direct child named `openpilot-manager` under `root`:
        //    STILL rejected even if its PID is passed as exempt_spinner_pid.
        let manager_exe = bin_dir.join("openpilot-manager");
        fs::copy(sleep_bin, &manager_exe).unwrap();
        let mut manager = Command::new(&manager_exe).arg("30").spawn().unwrap();
        let manager_pid = manager.id();
        let err = require_fresh_start(dir.path(), Some(manager_pid)).unwrap_err();
        assert!(
            err.to_string().contains("live old runtime owner"),
            "non-spinner executable must never be exempted: {err}"
        );
        let _ = manager.kill();
        let _ = manager.wait();
    }

    #[test]
    fn require_fresh_start_skips_unrelated_foreign_uid_and_blocks_foreign_uid_in_root() {
        let root = tempfile::tempdir().unwrap();
        let canonical_root = root.path().canonicalize().unwrap();
        let proc_root = tempfile::tempdir().unwrap();

        let pid1 = proc_root.path().join("1");
        fs::create_dir_all(&pid1).unwrap();
        fs::write(pid1.join("cmdline"), b"/sbin/init\0").unwrap();

        const COMMA_UID: u32 = 1000;
        require_fresh_start_with(
            root.path(),
            None,
            proc_root.path(),
            COMMA_UID,
            |_| Err(std::io::Error::from(std::io::ErrorKind::PermissionDenied)),
            |_| Ok(0),
        )
        .expect("unrelated foreign-UID OS daemon should not block fresh start");

        let pid99 = proc_root.path().join("99");
        fs::create_dir_all(&pid99).unwrap();
        let cmdline = format!(
            "{}/rust/bin/jetlink-root\0boot\0",
            canonical_root.display()
        );
        fs::write(pid99.join("cmdline"), cmdline.as_bytes()).unwrap();

        let err = require_fresh_start_with(
            root.path(),
            None,
            proc_root.path(),
            COMMA_UID,
            |_| Err(std::io::Error::from(std::io::ErrorKind::PermissionDenied)),
            |_| Ok(0),
        )
        .unwrap_err();
        assert!(
            err.to_string().contains("live old runtime owner 99"),
            "foreign-UID process referencing root in cmdline must block source exchange: {err}"
        );
    }
}
