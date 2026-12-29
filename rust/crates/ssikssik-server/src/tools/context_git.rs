use super::{
    context::Context,
    runner::{Completed, Failure},
    text,
};
use crate::{Error, Value};
use std::{os::fd::AsFd, sync::Arc};

impl Context {
    pub async fn repair(
        &self,
        remote: Option<String>,
        upstream: bool,
    ) -> Result<Completed, Failure> {
        let config = Arc::clone(&self.config);
        let lock = self.runner.lock.clone();
        let runner = self.runner.clone();
        let output = tokio::task::spawn_blocking(move || {
            crate::git_config::repair_git_config(
                &crate::git_config::Repository {
                    directory: &config.paths.repository,
                    launcher: &config.paths.launcher,
                    lock: lock.as_ref().map(|file| file.as_fd()),
                    manual: config.params.as_ref().map(|params| (&runner, params)),
                },
                remote.as_deref(),
                upstream,
            )
        })
        .await
        .map_err(|error| Error::Source(error.to_string()))??;
        self.clear_cache()?;
        if self.streaming() {
            self.append(&(output.1.clone() + "\n"))?;
        }
        Ok(Completed {
            streams: None,
            code: output.0,
            output: output.1,
        })
    }
    pub async fn prepare_pull(&self) -> Result<(Completed, String), Failure> {
        let config = Arc::clone(&self.config);
        let lock = self.runner.lock.clone();
        let runner = self.runner.clone();
        let (code, output, target) = self
            .watch_git_transfer(|path| {
                tokio::task::spawn_blocking(move || {
                    crate::git_config::prepare_git_pull_with_status(
                        &crate::git_config::Repository {
                            directory: &config.paths.repository,
                            launcher: &config.paths.launcher,
                            lock: lock.as_ref().map(|file| file.as_fd()),
                            manual: config.params.as_ref().map(|params| (&runner, params)),
                        },
                        &path,
                    )
                })
            })
            .await
            .map_err(|error| Error::Source(error.to_string()))??;
        if self.streaming() {
            self.append(&(output.clone() + "\n"))?;
        }
        Ok((
            Completed {
                code,
                output,
                streams: None,
            },
            target,
        ))
    }
    pub fn record_staged_update(&self) -> Result<(), Failure> {
        let store = crate::git_state::Store::new(
            self.config
                .paths
                .history
                .parent()
                .unwrap_or(std::path::Path::new("."))
                .into(),
        );
        store.write_pull_time(
            &Value::Null,
            &crate::git_state::Time {
                seconds: Value::Float(text::time()),
                nanoseconds: Value::integer(0),
            },
        )?;
        Ok(())
    }
}

impl Context {
    pub async fn resolve_prebuilt(
        &self,
        base: &str,
        target: &str,
    ) -> Result<Result<Option<String>, String>, Failure> {
        let root = &self.config.paths.repository;
        let args = vec![
            root.join("rust/bin/openpilot-runtime-install")
                .to_string_lossy()
                .into_owned(),
            "--resolve-prebuilt".into(),
            "--root".into(),
            root.to_string_lossy().into_owned(),
            "--base".into(),
            base.into(),
            "--target".into(),
            target.into(),
        ];
        let output = self.download_manual_pull(&args, 30).await?;
        Ok(crate::git_status::parse_prebuilt_resolution(
            output.code,
            &output.output,
        ))
    }
    pub async fn stage_update(
        &self,
        target: &str,
        branch: Option<&str>,
        detach: bool,
        ff_only: bool,
    ) -> Result<Completed, Failure> {
        self.stage_update_inner(target, branch, detach, ff_only, false)
            .await
    }
    pub async fn stage_update_manual(
        &self,
        target: &str,
        branch: Option<&str>,
        detach: bool,
        ff_only: bool,
    ) -> Result<Completed, Failure> {
        self.stage_update_inner(target, branch, detach, ff_only, true)
            .await
    }
    async fn stage_update_inner(
        &self,
        target: &str,
        branch: Option<&str>,
        detach: bool,
        ff_only: bool,
        allow_onroad: bool,
    ) -> Result<Completed, Failure> {
        self.progress("prepare verified native source and package", 0, 0)?;
        let root = &self.config.paths.repository;
        if allow_onroad
            && ff_only
            && root.join(".git/shallow").is_file()
            && crate::git_status::is_prebuilt_runtime_repo(root)
        {
            // Resolve the prebuilt revision first. This also covers a cached
            // tip that finished building between Get and Apply.
            let result = self
                .watch_git_transfer(|path| async move {
                    let args = [
                        "bash",
                        "scripts/ssikssik_git_download.sh",
                        "materialize",
                        target,
                        &path,
                    ]
                    .map(str::to_owned);
                    self.download_manual_pull(&args, super::download::GIT_DOWNLOAD_SECONDS)
                        .await
                })
                .await;
            let files = match result {
                Err(Failure::Timeout) => {
                    return Ok(Completed {
                        code: 1,
                        output: super::download::DOWNLOAD_TIMEOUT.into(),
                        streams: None,
                    })
                }
                other => other?,
            };
            if files.code != 0 {
                return Ok(files);
            }
        }
        let mut args = vec![
            root.join("rust/bin/openpilot-runtime-install")
                .to_string_lossy()
                .into_owned(),
            "--stage-update".into(),
            "--root".into(),
            root.to_string_lossy().into_owned(),
            "--target".into(),
            target.into(),
        ];
        if let Some(branch) = branch {
            args.extend(["--branch".into(), branch.into()]);
        }
        if detach {
            args.push("--detach".into());
        }
        if ff_only {
            args.push("--ff-only".into());
        }
        let output = self.download_runtime_stage(&args, allow_onroad).await?;
        self.append(&output.output)?;
        Ok(output)
    }
}
