//! Explicit Git/package transfers share one process-group guard.
//! Transfers stay offroad-only unless manual git_pull opts into allow_onroad.
use super::{
    context::Context,
    runner::{Command, Completed, Failure, Runner},
};
use crate::git_status::{offroad, onroad};
use openpilot_params::Params;
use std::{
    collections::HashSet,
    fs, io,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    time::Duration,
};

pub(crate) const GIT_DOWNLOAD_SECONDS: u64 = 600;
pub(crate) const DOWNLOAD_TIMEOUT: &str =
    "Git 다운로드가 10분을 초과했습니다. 네트워크를 확인한 뒤 다시 시도해 주세요.";
pub(super) const OFFROAD_REQUIRED: &str =
    "주행 중이거나 시동 꺼짐을 확인할 수 없어 업데이트를 중단했습니다.";
pub(super) const ROAD_STATE_REQUIRED: &str = "시동 상태를 확인할 수 없어 업데이트를 중단했습니다.";

fn blocked() -> Completed {
    Completed {
        code: 1,
        output: OFFROAD_REQUIRED.into(),
        streams: None,
    }
}

fn road_unknown() -> Completed {
    Completed {
        code: 1,
        output: ROAD_STATE_REQUIRED.into(),
        streams: None,
    }
}

impl Context {
    pub(super) async fn download(
        &self,
        argv: &[String],
        timeout: u64,
    ) -> Result<Completed, Failure> {
        let Some(params) = &self.config.params else {
            return Ok(blocked());
        };
        run(&self.runner, params, argv, timeout).await
    }

    pub(super) async fn download_manual_pull(
        &self,
        argv: &[String],
        timeout: u64,
    ) -> Result<Completed, Failure> {
        let Some(params) = &self.config.params else {
            return Ok(road_unknown());
        };
        run_manual_pull(&self.runner, params, argv, timeout).await
    }
}

pub(crate) async fn run(
    runner: &Runner,
    params: &Params,
    argv: &[String],
    timeout: u64,
) -> Result<Completed, Failure> {
    run_with_mode(runner, params, argv, timeout, false, None).await
}

pub(crate) async fn run_manual_pull(
    runner: &Runner,
    params: &Params,
    argv: &[String],
    timeout: u64,
) -> Result<Completed, Failure> {
    run_with_mode(runner, params, argv, timeout, true, None).await
}

pub(crate) async fn run_with_mode(
    runner: &Runner,
    params: &Params,
    argv: &[String],
    timeout: u64,
    allow_onroad: bool,
    git_status_file: Option<&str>,
) -> Result<Completed, Failure> {
    if allow_onroad {
        if !(offroad(params) || onroad(params)) {
            return Ok(road_unknown());
        }
    } else if !offroad(params) {
        return Ok(blocked());
    }
    let fetch = matches!(argv, [git, op, ..] if git == "git" && op == "fetch")
        || matches!(argv, [bash, script, op, ..]
            if bash == "bash" && script == "scripts/ssikssik_git_download.sh"
                && matches!(op.as_str(), "import" | "materialize"));
    let packs = fetch
        .then(|| Packs::snapshot(&runner.repository).ok())
        .flatten();
    // Snapshot the original fetch first. The same group guard supervises Git and all retries.
    let wrapped;
    let argv = match (git_status_file, argv) {
        (Some(path), [git, op, ..])
            if git == "git" && matches!(op.as_str(), "ls-remote" | "fetch") =>
        {
            let mut args = ["bash", "scripts/ssikssik_git_download.sh", "transfer", path]
                .map(str::to_owned)
                .to_vec();
            args.extend_from_slice(&argv[1..]);
            wrapped = args;
            &wrapped[..]
        }
        _ => argv,
    };
    let command = Command {
        argv,
        cwd: Some(&runner.repository),
        timeout: Some(Duration::from_secs(timeout)),
    };
    let result = {
        // Runner::job always owns a separate session, including for sync HTTP.
        // Dropping the future kills its entire process group and reaps the leader.
        let task = runner.job(command, None);
        if allow_onroad {
            task.await
        } else {
            tokio::pin!(task);
            loop {
                tokio::select! {
                    result = &mut task => break result,
                    () = tokio::time::sleep(Duration::from_millis(250)) => {
                        if !offroad(params) {
                            break Ok(blocked());
                        }
                    }
                }
            }
        }
    };
    if !matches!(&result, Ok(done) if done.code == 0) {
        if let Some(packs) = packs {
            if let Err(error) = packs.cleanup(crate::repo_update::git_running).await {
                eprintln!("Git temporary pack cleanup skipped: {error}");
            }
        }
    }
    result
}

struct Packs {
    directory: PathBuf,
    id: (u64, u64),
    before: HashSet<PathBuf>,
}

fn files(directory: &Path) -> io::Result<HashSet<PathBuf>> {
    fs::read_dir(directory)?
        .map(|item| item.map(|entry| entry.path()))
        .collect()
}

fn pack_id(directory: &Path) -> io::Result<(u64, u64)> {
    for component in directory.ancestors().take(3) {
        if !component.symlink_metadata()?.is_dir() {
            return Err(io::Error::other("expected an ordinary Git pack directory"));
        }
    }
    let meta = directory.symlink_metadata()?;
    Ok((meta.dev(), meta.ino()))
}

impl Packs {
    fn snapshot(root: &Path) -> io::Result<Self> {
        let directory = root.join(".git/objects/pack");
        Ok(Self {
            id: pack_id(&directory)?,
            before: files(&directory)?,
            directory,
        })
    }

    async fn cleanup(self, busy: impl Fn() -> bool) -> io::Result<()> {
        if pack_id(&self.directory)? != self.id || busy() {
            return Ok(());
        }
        let after = files(&self.directory)?;
        let mut new = after.difference(&self.before).filter(|path| {
            path.file_name()
                .and_then(|name| name.to_str())
                .and_then(|name| name.strip_prefix("tmp_pack_"))
                .is_some_and(|name| {
                    name.len() == 6 && name.bytes().all(|b| b.is_ascii_alphanumeric())
                })
        });
        let Some(path) = new.next() else {
            return Ok(());
        };
        let meta = path.symlink_metadata()?;
        if new.next().is_some() || !meta.is_file() || meta.nlink() != 1 {
            return Ok(());
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
        if pack_id(&self.directory)? != self.id || busy() {
            return Ok(());
        }
        let current = path.symlink_metadata()?;
        let identity = |m: &fs::Metadata| {
            (
                m.dev(),
                m.ino(),
                m.size(),
                m.mtime(),
                m.mtime_nsec(),
                m.nlink(),
                m.mode(),
            )
        };
        if identity(&meta) == identity(&current) {
            fs::remove_file(path)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn cleanup_only_removes_one_new_regular_unshared_pack() {
        let dir = tempfile::tempdir().unwrap();
        let pack = dir.path().join(".git/objects/pack");
        fs::create_dir_all(&pack).unwrap();
        let old = pack.join("tmp_pack_000000");
        let new = pack.join("tmp_pack_abcDEF");
        let other = pack.join("pack-final.pack");
        fs::write(&old, "old").unwrap();
        let snapshot = || Packs::snapshot(dir.path()).unwrap();
        let initial = snapshot();
        let busy = snapshot();
        let ambiguous = snapshot();
        fs::write(&new, "failed").unwrap();
        fs::write(&other, "good").unwrap();
        busy.cleanup(|| true).await.unwrap();
        assert!(new.exists());
        let second = pack.join("tmp_pack_abcdef");
        fs::write(&second, "").unwrap();
        ambiguous.cleanup(|| false).await.unwrap();
        assert!(new.exists());
        fs::remove_file(&second).unwrap();
        initial.cleanup(|| false).await.unwrap();
        assert!(!new.exists() && old.exists() && other.exists());
        let links = snapshot();
        std::os::unix::fs::symlink(&old, &new).unwrap();
        links.cleanup(|| false).await.unwrap();
        assert!(new.is_symlink());
        let links = snapshot();
        fs::hard_link(&other, &second).unwrap();
        links.cleanup(|| false).await.unwrap();
        assert!(second.exists());
        let replaced = snapshot();
        fs::rename(&pack, pack.with_file_name("old-pack")).unwrap();
        fs::create_dir(&pack).unwrap();
        let foreign = pack.join("tmp_pack_111111");
        fs::write(&foreign, "unrelated").unwrap();
        replaced.cleanup(|| false).await.unwrap();
        assert!(foreign.exists());
    }
}
