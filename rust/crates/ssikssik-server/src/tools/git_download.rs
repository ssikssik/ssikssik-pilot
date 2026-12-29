//! Moving Get writes only to a sibling bare repository. Applying that exact
//! download requires separate consent and atomic prebuilt staging before reboot.
use super::{
    context::{Context, Reply},
    runner::{Command, Completed, Failure},
};
use crate::{git_status, Error, Value};
use std::time::Duration;

const SCRIPT: &str = "scripts/ssikssik_git_download.sh";

impl Context {
    // Keep telemetry out of the SHA receipt and Git diagnostics out of the job log.
    pub(super) async fn watch_git_transfer<F: std::future::Future>(
        &self,
        start: impl FnOnce(String) -> F,
    ) -> F::Output {
        if !self.streaming() {
            return start(String::new()).await;
        }
        let Ok(dir) = tempfile::tempdir() else {
            return start(String::new()).await;
        };
        let path = dir.path().join("progress");
        let task = start(path.to_string_lossy().into_owned());
        tokio::pin!(task);
        let mut previous = String::new();
        let mut ticker = tokio::time::interval(Duration::from_millis(250));
        loop {
            tokio::select! {
                result = &mut task => return result,
                _ = ticker.tick() => {
                    let Ok(line) = std::fs::read_to_string(&path) else { continue };
                    if line.starts_with("git:") && line != previous {
                        if let Err(error) = self.progress(line.trim(), 0, 0) {
                            eprintln!("Git progress: {error}");
                        }
                        previous = line;
                    }
                }
            }
        }
    }
}

fn valid_target(sha: &str) -> bool {
    sha.len() == 40
        && sha
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

fn road_known(params: &openpilot_params::Params) -> bool {
    git_status::offroad(params) || git_status::onroad(params)
}

pub(super) async fn get(context: &Context) -> Result<Reply, Failure> {
    if !context
        .config
        .params
        .as_ref()
        .is_some_and(git_status::onroad)
    {
        return Ok(Reply::error(
            409,
            "시동 상태가 변경되었습니다. 새로고침 후 다시 시도하세요.",
        ));
    }
    context.progress("Downloading update", 0, 0)?;
    let result = context
        .watch_git_transfer(|path| async move {
            let args =
                ["nice", "-n", "15", "bash", SCRIPT, "get", &path, "prebuilt"].map(str::to_owned);
            context
                .bounded(&args, super::download::GIT_DOWNLOAD_SECONDS)
                .await
        })
        .await;
    let result = match result {
        Err(Failure::Timeout) => return Ok(Reply::error(409, super::download::DOWNLOAD_TIMEOUT)),
        other => other?,
    };
    if result.code != 0 {
        return Ok(Reply::error(409, &result.output));
    }
    let receipt = result
        .output
        .trim()
        .split_once(' ')
        .and_then(|(sha, n)| Some((sha, n.parse::<u64>().ok()?)));
    let Some((sha, count)) = receipt.filter(|(sha, _)| valid_target(sha)) else {
        return Ok(Reply::error(409, "Invalid download result"));
    };
    context.progress("Checking downloaded update", 0, 0)?;
    let root = &context.config.paths.repository;
    let mut effective_sha = sha.to_owned();
    let mut effective_count = count;
    let mut prebuilt_pending = false;
    if count > 0 && git_status::is_prebuilt_runtime_repo(root) {
        let Some(parent) = root.parent() else {
            return Ok(Reply::error(409, "Invalid repository layout"));
        };
        let alt = format!(
            "GIT_ALTERNATE_OBJECT_DIRECTORIES={}",
            parent
                .join(".ssikssik-git-download/objects.git/objects")
                .display()
        );
        let installer = root.join("rust/bin/openpilot-runtime-install");
        let installer = installer.to_string_lossy();
        let root_str = root.to_string_lossy();
        let check = run_command(
            context,
            &[
                "env",
                &alt,
                &installer,
                "--resolve-prebuilt",
                "--root",
                &root_str,
                "--base",
                "HEAD",
                "--target",
                sha,
            ],
            30,
        )
        .await?;
        match git_status::parse_prebuilt_resolution(check.code, &check.output) {
            Ok(Some(ready)) => {
                if ready != sha {
                    let counted = run_command(
                        context,
                        &[
                            "env",
                            "GIT_ALLOW_PROTOCOL=",
                            "GIT_NO_LAZY_FETCH=1",
                            &alt,
                            "git",
                            "rev-list",
                            "--count",
                            &format!("HEAD..{ready}"),
                        ],
                        15,
                    )
                    .await?;
                    if counted.code != 0 {
                        return Ok(Reply::error(409, &counted.output));
                    }
                    let Ok(ready_count) = counted.output.trim().parse::<u64>() else {
                        return Ok(Reply::error(409, "Invalid prebuilt commit count"));
                    };
                    effective_sha = ready;
                    effective_count = ready_count;
                    prebuilt_pending = true;
                }
            }
            Ok(None) => {
                let head = run_command(
                    context,
                    &[
                        "env",
                        "GIT_ALLOW_PROTOCOL=",
                        "GIT_NO_LAZY_FETCH=1",
                        "git",
                        "rev-parse",
                        "HEAD",
                    ],
                    10,
                )
                .await?;
                effective_sha = if head.code == 0 && valid_target(head.output.trim()) {
                    head.output.trim().to_owned()
                } else {
                    sha.to_owned()
                };
                effective_count = 0;
                prebuilt_pending = true;
            }
            Err(error) => return Ok(Reply::error(409, &error)),
        }
    }
    context.progress("Saving download state", 0, 0)?;
    // A fetch can contain commits whose runtime is still building. Only mark
    // the revision the installer actually resolved, and never the raw tip.
    if effective_count > 0 && git_status::is_prebuilt_runtime_repo(root) {
        // The Git cache is isolated until Apply. Finish only the resolved
        // tree here and do not publish its receipt until the batch succeeds.
        let selected = effective_sha.as_str();
        let saved = context
            .watch_git_transfer(|path| async move {
                let args = [
                    "nice",
                    "-n",
                    "15",
                    "bash",
                    SCRIPT,
                    "applicable",
                    sha,
                    selected,
                    &path,
                ]
                .map(str::to_owned);
                context
                    .bounded(&args, super::download::GIT_DOWNLOAD_SECONDS)
                    .await
            })
            .await;
        let saved = match saved {
            Err(Failure::Timeout) => {
                return Ok(Reply::error(409, super::download::DOWNLOAD_TIMEOUT))
            }
            other => other?,
        };
        if saved.code != 0 {
            return Ok(Reply::error(409, &saved.output));
        }
    }
    context.clear_cache()?;
    let body = if prebuilt_pending {
        Value::object([
            ("ok", Value::Bool(true)),
            ("downloaded_head", Value::text(&effective_sha)),
            ("behind", Value::integer(effective_count)),
            ("reboot_required", Value::Bool(false)),
            ("prebuilt_pending", Value::Bool(true)),
        ])
    } else {
        Value::object([
            ("ok", Value::Bool(true)),
            ("downloaded_head", Value::text(&effective_sha)),
            ("behind", Value::integer(effective_count)),
            ("reboot_required", Value::Bool(false)),
        ])
    };
    Ok(Reply::ok(body))
}

async fn run_command(context: &Context, args: &[&str], timeout: u64) -> Result<Completed, Failure> {
    let argv = args.iter().copied().map(str::to_owned).collect::<Vec<_>>();
    context
        .runner
        .job(
            Command {
                argv: &argv,
                cwd: Some(&context.config.paths.repository),
                timeout: Some(Duration::from_secs(timeout)),
            },
            None,
        )
        .await
}

pub(super) async fn apply(context: &Context, body: &Value) -> Result<Reply, Failure> {
    let Some(params) = context.config.params.as_ref().filter(|p| road_known(p)) else {
        return Ok(Reply::error(409, super::download::ROAD_STATE_REQUIRED));
    };
    let target = body.get("target").string().unwrap_or_default();
    let root = &context.config.paths.repository;
    if !valid_target(&target) || !git_status::is_prebuilt_runtime_repo(root) {
        return Ok(Reply::error(409, "Invalid download or runtime"));
    }
    let imported = run_command(context, &["bash", SCRIPT, "import", &target], 60).await?;
    if imported.code != 0 {
        return Ok(Reply::error(409, &imported.output));
    }
    let installer = root.join("rust/bin/openpilot-runtime-install");
    let installer = installer.to_string_lossy();
    let root = root.to_string_lossy();
    let check = run_command(
        context,
        &[
            &installer,
            "--resolve-prebuilt",
            "--root",
            &root,
            "--base",
            "HEAD",
            "--target",
            &target,
        ],
        30,
    )
    .await?;
    let effective_target = match git_status::parse_prebuilt_resolution(check.code, &check.output) {
        Ok(Some(ready)) => ready,
        Ok(None) => {
            return Ok(Reply::error(
                409,
                "이 버전의 사전빌드가 아직 준비되지 않았습니다.",
            ))
        }
        Err(error) => return Ok(Reply::error(409, &error)),
    };
    let stage = context
        .stage_update_manual(&effective_target, None, false, true)
        .await?;
    if stage.code != 0 {
        return Ok(Reply::error(409, &stage.output));
    }
    context.clear_cache()?;
    context.record_staged_update()?;
    params
        .put_bool("DoReboot", true)
        .map_err(|e| Error::Source(e.to_string()))?;
    Ok(Reply::ok(Value::object([
        ("ok", Value::Bool(true)),
        ("out", Value::text("reboot requested")),
        ("staged_commit", Value::text(&effective_target)),
    ])))
}
