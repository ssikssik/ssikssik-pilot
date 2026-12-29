use super::{
    context::{Context, Reply},
    runner::{Completed, Failure},
};
use crate::{json_fields::set, Value};
use std::sync::Arc;

pub(super) async fn run(context: &Context) -> Result<Reply, Failure> {
    context.progress("Preparing update", 0, 0)?;
    let (prepared, target) = context.prepare_pull().await?;
    if prepared.code != 0 {
        return context.result(prepared, None);
    }
    let before = context.git(&["rev-parse", "HEAD"], 15, false).await?;
    if before.code != 0 {
        return context.result(before, None);
    }
    let before_sha = before.output.trim();
    let upstream_sha = target.trim();
    context.progress("Checking runtime build", 0, 0)?;
    let mut prebuilt_note = String::new();
    let effective_target = if before_sha != upstream_sha
        && crate::git_status::is_prebuilt_runtime_repo(&context.config.paths.repository)
    {
        match context.resolve_prebuilt(before_sha, upstream_sha).await? {
            Ok(Some(ready_sha)) => {
                if ready_sha != upstream_sha {
                    prebuilt_note = format!(
                        "Latest commit {} is still building; updating to latest prebuilt commit {}.",
                        &upstream_sha[..upstream_sha.len().min(10)],
                        &ready_sha[..ready_sha.len().min(10)],
                    );
                    context.append(&(prebuilt_note.clone() + "\n"))?;
                }
                ready_sha
            }
            Ok(None) => {
                let message = "최신 커밋의 사전빌드가 아직 완료되지 않았습니다. 빌드 완료 후 다시 시도하세요.\nAlready up to date.";
                context.append(&(message.to_owned() + "\n"))?;
                let output = format!("{}\n{}", prepared.output, message)
                    .trim()
                    .to_owned();
                let summary =
                    super::git_summary::build(context, before_sha, before_sha, &output).await?;
                context.clear_cache()?;
                let mut reply = context.result(
                    Completed {
                        code: 0,
                        output,
                        streams: None,
                    },
                    Some(("git_result_pull_done", Value::Null)),
                )?;
                set(&mut reply.value, "update_summary", summary)?;
                set(&mut reply.value, "staged", Value::Bool(false))?;
                set(&mut reply.value, "staged_commit", Value::text(before_sha))?;
                set(&mut reply.value, "reboot_required", Value::Bool(false))?;
                return Ok(reply);
            }
            Err(error) => {
                context.append(&(error.clone() + "\n"))?;
                let output = format!("{}\n{}", prepared.output, error).trim().to_owned();
                context.clear_cache()?;
                return context.result(
                    Completed {
                        code: 1,
                        output,
                        streams: None,
                    },
                    None,
                );
            }
        }
    } else {
        upstream_sha.to_owned()
    };
    context.progress("Staging update", 0, 0)?;
    let staged = context
        .stage_update_manual(&effective_target, None, false, true)
        .await?;
    let ok = staged.code == 0;
    let output = [
        prepared.output.as_str(),
        prebuilt_note.as_str(),
        staged.output.as_str(),
    ]
    .into_iter()
    .filter(|part| !part.is_empty())
    .collect::<Vec<_>>()
    .join("\n");
    if ok {
        if let (Some(runtime), Some(lock)) = (&context.config.auto_update, &context.runner.lock) {
            runtime
                .clear_for_tools(Arc::clone(lock), context.runner.stopped.clone())
                .await
                .map_err(|error| crate::Error::Source(error.to_string()))?;
        }
    }
    let updated = ok && before_sha != effective_target;
    let summary = if ok {
        if updated {
            context.record_staged_update()?;
        }
        Some(super::git_summary::build(context, before_sha, &effective_target, &output).await?)
    } else {
        None
    };
    context.clear_cache()?;
    let mut reply = context.result(
        Completed {
            code: staged.code,
            output,
            streams: None,
        },
        Some(("git_result_pull_done", Value::Null)),
    )?;
    if let Some(summary) = summary {
        set(&mut reply.value, "update_summary", summary)?;
    }
    set(&mut reply.value, "staged", Value::Bool(ok))?;
    set(
        &mut reply.value,
        "staged_commit",
        Value::text(&effective_target),
    )?;
    set(&mut reply.value, "reboot_required", Value::Bool(updated))?;
    Ok(reply)
}

#[cfg(test)]
mod tests {
    use super::super::{
        config::{Config, Paths},
        context::Context,
        jobs::Store,
        runner::Runner,
    };
    use crate::Value;
    use std::{
        fs,
        os::unix::fs::PermissionsExt,
        path::{Path, PathBuf},
        process::Command,
        sync::Arc,
    };
    use tokio::sync::watch;

    fn run_git(dir: &Path, args: &[&str]) -> String {
        let out = Command::new("git")
            .arg("-C")
            .arg(dir)
            .args(args)
            .env("GIT_TERMINAL_PROMPT", "0")
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "git {args:?} failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        String::from_utf8_lossy(&out.stdout).trim().to_owned()
    }

    fn launcher_path() -> PathBuf {
        let exe = std::env::current_exe().unwrap();
        let dir = exe.parent().unwrap();
        let candidate = dir.join("openpilot-process-child");
        if candidate.is_file() {
            return candidate;
        }
        dir.parent().unwrap().join("openpilot-process-child")
    }

    fn read_status(repo: &Path) -> Arc<crate::git_status::Service> {
        crate::git_status::Service::with_clock(
            crate::git_status::Repository {
                directory: repo.to_owned(),
                lock: repo.parent().unwrap().join("status.lock"),
                launcher: launcher_path(),
            },
            || 1_700_000_000.0,
        )
    }

    fn make_context(temp: &Path, repo: &Path, launcher: &Path) -> (watch::Sender<bool>, Context) {
        let state = temp.join("state");
        fs::create_dir_all(&state).unwrap();
        let history = state.join("tool_jobs.json");
        let params = openpilot_params::Params::open(&temp.join("params"), "d").unwrap();
        params.put_bool("IsOffroad", true).unwrap();
        params.put_bool("IsOnroad", false).unwrap();
        let config = Arc::new(Config {
            paths: Paths {
                repository: repo.to_path_buf(),
                lock: temp.join("repo.lock"),
                launcher: launcher.to_path_buf(),
                videos: temp.join("videos"),
                logs: temp.join("logs"),
                calibration: [temp.join("cal1"), temp.join("cal2")],
                tmux_log: temp.join("tmux.log"),
                backup: temp.join("backup"),
                history: history.clone(),
            },
            params: Some(params),
            git_status: None,
            auto_update: None,
        });
        let (tx, stopped) = watch::channel(false);
        (
            tx,
            Context {
                config,
                jobs: Store::new(history),
                id: None,
                runner: Runner {
                    repository: repo.to_path_buf(),
                    launcher: launcher.to_path_buf(),
                    lock: None,
                    stopped,
                },
            },
        )
    }

    #[tokio::test]
    async fn git_progress_is_visible_before_the_receipt() {
        let temp = tempfile::tempdir().unwrap();
        let (_stop, mut context) = make_context(temp.path(), temp.path(), &launcher_path());
        let id = context
            .jobs
            .create(Value::text("git_pull"), Value::object([]), None)
            .unwrap();
        context.id = Some(id.clone());
        let sample = "git:receive 32 1.24 MiB | 12.00 KiB/s";
        context
            .watch_git_transfer(|path| async {
                fs::write(path, sample).unwrap();
                tokio::time::timeout(std::time::Duration::from_secs(3), async {
                    loop {
                        let job = super::super::jobs::Store::snapshot(
                            context.jobs.get(&id).unwrap().unwrap(),
                        );
                        if job.get("message").text_eq(sample) {
                            break;
                        }
                        tokio::time::sleep(std::time::Duration::from_millis(25)).await;
                    }
                })
                .await
                .unwrap();
            })
            .await;
    }

    #[tokio::test]
    async fn stages_publish_download_bytes_and_switch_to_applying() {
        let temp = tempfile::tempdir().unwrap();
        let (_stop, mut context) = make_context(temp.path(), temp.path(), &launcher_path());
        let id = context
            .jobs
            .create(Value::text("git_pull"), Value::object([]), None)
            .unwrap();
        context.id = Some(id.clone());
        let script = r#"printf 'download 42 120\n' > "$SSIKSSIK_WEB_UPDATE_STATUS"
            sleep 0.7
            printf 'applying\n' > "$SSIKSSIK_WEB_UPDATE_STATUS"
            sleep 0.7"#;
        let argv = ["bash", "-c", script].map(str::to_owned);
        let capture = async {
            let sample = || {
                super::super::jobs::Store::snapshot(context.jobs.get(&id).unwrap().unwrap())
                    .get("runtime_transfer")
                    .clone()
            };
            for (phase, expected) in [("download", Some(42)), ("applying", None)] {
                let progress = tokio::time::timeout(std::time::Duration::from_secs(3), async {
                    loop {
                        let status = sample();
                        if status.get("phase").text_eq(phase) {
                            break status;
                        }
                        tokio::time::sleep(std::time::Duration::from_millis(25)).await;
                    }
                })
                .await
                .unwrap();
                if let Some(expected) = expected {
                    assert!(progress.get("received").number_eq(expected));
                    assert!(progress.get("total").number_eq(120));
                } else {
                    assert!(!progress.has("received"));
                }
            }
        };
        let (job, ()) = tokio::join!(context.download_runtime_stage(&argv, true), capture);
        assert_eq!(job.unwrap().code, 0);
    }

    #[tokio::test]
    async fn ignition_change_cancels_the_transfer_and_its_helpers() {
        use std::time::Duration;
        use tokio::time::{sleep, timeout};

        let temp = tempfile::tempdir().unwrap();
        let (_stop_tx, mut ctx) = make_context(temp.path(), temp.path(), &launcher_path());
        let params = ctx.config.params.as_ref().unwrap().clone();
        let argv = ["sh", "-c", "(sleep 1; touch leaked) & touch started; wait"].map(str::to_owned);
        let ignition = async {
            while !temp.path().join("started").exists() {
                sleep(Duration::from_millis(10)).await;
            }
            params.put_bool("IsOnroad", true).unwrap();
        };
        let (result, _) = tokio::join!(
            ctx.download(&argv, 5),
            timeout(Duration::from_secs(4), ignition)
        );
        assert!(temp.path().join("started").exists());
        assert_eq!(
            result.unwrap().output,
            super::super::download::OFFROAD_REQUIRED
        );
        sleep(Duration::from_millis(1100)).await;
        assert!(!temp.path().join("leaked").exists());
        let body = Value::object([("action", Value::text("git_pull"))]);
        let reply = super::super::dispatch::run(&mut ctx, &body).await.unwrap();
        assert_eq!(reply.status, 409);
        assert!(!ctx.config.paths.lock.exists());
    }

    #[tokio::test]
    async fn driving_get_reuses_a_separate_cache_and_never_stages() {
        let temp = tempfile::tempdir().unwrap();
        let source = temp.path().join("source");
        let device = temp.path().join("device");
        fs::create_dir(&source).unwrap();
        let git = |args: &[&str]| run_git(&source, args);
        git(&["init", "-b", "main"]);
        git(&["config", "user.name", "Test"]);
        git(&["config", "user.email", "test@example.com"]);
        git(&["config", "commit.gpgsign", "false"]);
        fs::create_dir(source.join("scripts")).unwrap();
        fs::write(
            source.join("scripts/ssikssik_git_download.sh"),
            include_bytes!("../../../../../scripts/ssikssik_git_download.sh"),
        )
        .unwrap();
        git(&["add", "scripts/ssikssik_git_download.sh"]);
        git(&["commit", "-m", "base"]);
        let base = git(&["rev-parse", "HEAD"]);
        let url = format!("file://{}", source.display());
        run_git(temp.path(), &["clone", "--depth=1", &url, "device"]);
        git(&["commit", "--allow-empty", "-m", "next"]);
        let tip = git(&["rev-parse", "HEAD"]);
        let get = Value::object([("action", Value::text("git_download"))]);
        for _ in 0..2 {
            let (_stop, mut ctx) = make_context(temp.path(), &device, &launcher_path());
            let params = ctx.config.params.as_ref().unwrap().clone();
            params.put_bool("IsOffroad", false).unwrap();
            params.put_bool("IsOnroad", true).unwrap();
            let reply = super::super::dispatch::run(&mut ctx, &get).await.unwrap();
            assert_eq!(reply.value.get("downloaded_head"), &Value::text(&tip));
            assert_eq!(reply.value.get("behind"), &Value::integer(1));
            assert!(!params.get_bool("DoReboot").unwrap());
            assert_eq!(run_git(&device, &["rev-parse", "HEAD"]), base);
            assert_eq!(run_git(&device, &["rev-parse", "origin/main"]), base);
            assert_ne!(
                ctx.git(&["cat-file", "-e", &tip], 10, false)
                    .await
                    .unwrap()
                    .code,
                0
            );
        }
        let service = read_status(&device);
        let downloaded = service.get(true).await.unwrap();
        assert_eq!(downloaded.head.as_ref(), Some(&base));
        assert_eq!(downloaded.download, Some((tip.clone(), true)));
        assert_eq!(downloaded.behind, 0);
        assert!(downloaded.counts_known);
        assert!(service
            .pending_commits(&downloaded, &0.into())
            .await
            .unwrap()
            .is_empty());
        assert!(!device.join(".git/FETCH_HEAD").exists());
        let (_stop, ctx) = make_context(temp.path(), &device, &launcher_path());
        let (done, pinned) = ctx.prepare_pull().await.unwrap();
        assert_eq!(done.code, 0, "{}", done.output);
        assert!(done.output.contains("previously downloaded"));
        assert_eq!(pinned.trim(), tip);
    }

    #[tokio::test]
    async fn shallow_branch_tools_list_without_fetching_unselected_trees() {
        let temp = tempfile::tempdir().unwrap();
        let source = temp.path().join("source");
        let device = temp.path().join("device");
        fs::create_dir(&source).unwrap();
        let git = |args: &[&str]| run_git(&source, args);
        git(&["init", "-b", "main"]);
        git(&["config", "user.name", "Test"]);
        git(&["config", "user.email", "test@example.com"]);
        git(&["config", "commit.gpgsign", "false"]);
        let commit = |message: &str| {
            git(&["commit", "--allow-empty", "-m", message]);
            git(&["rev-parse", "HEAD"])
        };
        commit("base");
        commit("main");
        git(&["checkout", "-b", "feature/one"]);
        commit("old feature");
        let feature = commit("feature");
        git(&["checkout", "main"]);
        let url = format!("file://{}", source.display());
        run_git(temp.path(), &["clone", "--depth=1", &url, "device"]);
        let local = |args: &[&str]| run_git(&device, args);
        local(&["remote", "set-branches", "origin", "*"]);
        local(&["update-ref", "refs/remotes/origin/stale", "HEAD"]);
        let latest = commit("fast-forward");
        git(&["branch", "alias"]);
        let (_tx, ctx) = make_context(temp.path(), &device, &launcher_path());

        let (fetch, refs) = ctx.list_refs(true).await.unwrap();
        assert_eq!(fetch.code, 0, "{}", fetch.output);
        let listed = refs.unwrap();
        assert!(listed.lines().any(|name| name == "origin/feature/one"));
        assert_ne!(local(&["rev-parse", "origin/main"]), latest);
        assert!(!local(&["for-each-ref", "refs/remotes/origin/stale"]).is_empty());
        assert_eq!(ctx.sync_refs().await.unwrap().code, 0);
        assert_eq!(local(&["rev-parse", "origin/main"]), latest);
        assert!(local(&["for-each-ref", "refs/remotes/origin/stale"]).is_empty());
        assert_ne!(
            ctx.git(&["cat-file", "-e", &feature], 15, false)
                .await
                .unwrap()
                .code,
            0
        );
        let (fetch, names) = ctx.list_refs(false).await.unwrap();
        assert_eq!(fetch.code, 0, "{}", fetch.output);
        assert!(names.unwrap().lines().any(|name| name == "feature/one"));
        // A new name for an already-present tip must not make that tip shallow.
        assert_eq!(ctx.fetch_branch("origin", "alias").await.unwrap().code, 0);
        assert_eq!(local(&["rev-list", "--count", "origin/alias"]), "2");
        let selected = ctx.fetch_branch("origin", "feature/one").await.unwrap();
        assert_eq!(selected.code, 0, "{}", selected.output);
        assert_eq!(local(&["rev-list", "--count", "origin/feature/one"]), "1");
        assert_eq!(local(&["rev-parse", "origin/feature/one"]), feature);
        // A differently named local branch must keep its full fast-forward path.
        local(&["branch", "--track", "mine", "origin/feature/one"]);
        git(&["checkout", "feature/one"]);
        let updated = commit("updated");
        assert_eq!(ctx.sync_refs().await.unwrap().code, 0);
        assert_eq!(local(&["rev-parse", "origin/feature/one"]), updated);
        assert_eq!(
            local(&["merge-base", "mine", "origin/feature/one"]),
            feature
        );
        let reset_tip = commit("reset target");
        assert_eq!(
            ctx.fetch_branch("origin", "feature/one")
                .await
                .unwrap()
                .code,
            0
        );
        assert_eq!(local(&["rev-parse", "origin/feature/one"]), reset_tip);
        // Never hand an obsolete branch to the runtime installer.
        git(&["branch", "-m", "feature/renamed"]);
        assert_ne!(
            ctx.fetch_branch("origin", "feature/one")
                .await
                .unwrap()
                .code,
            0
        );
        assert_ne!(ctx.fetch_branch("origin", "*").await.unwrap().code, 0);

        // A full clone must not fetch any branch either.
        run_git(temp.path(), &["clone", &url, "full"]);
        let full = temp.path().join("full");
        let (_full_tx, full_ctx) = make_context(temp.path(), &full, &launcher_path());
        git(&["branch", "added"]);
        let (fetch, refs) = full_ctx.list_refs(true).await.unwrap();
        assert_eq!(fetch.code, 0, "{}", fetch.output);
        assert!(refs.unwrap().lines().any(|name| name == "origin/added"));
        assert!(run_git(&full, &["for-each-ref", "refs/remotes/origin/added"]).is_empty());
    }

    #[tokio::test]
    async fn git_pull_waits_when_unbuilt_and_stages_latest_prebuilt_ancestor() {
        let launcher = launcher_path();
        assert!(launcher.is_file());
        let temp = tempfile::tempdir().unwrap();
        let remote = temp.path().join("remote.git");
        let work = temp.path().join("work");
        let device = temp.path().join("device");

        fs::create_dir_all(&remote).unwrap();
        run_git(&remote, &["init", "--bare", "-b", "ssikssik-rust"]);
        run_git(
            temp.path(),
            &["clone", remote.to_str().unwrap(), work.to_str().unwrap()],
        );
        run_git(&work, &["checkout", "-B", "ssikssik-rust"]);
        run_git(&work, &["config", "user.name", "Test"]);
        run_git(&work, &["config", "user.email", "test@example.com"]);
        run_git(&work, &["config", "commit.gpgsign", "false"]);
        fs::create_dir(work.join("scripts")).unwrap();
        fs::write(
            work.join("scripts/ssikssik_git_download.sh"),
            include_bytes!("../../../../../scripts/ssikssik_git_download.sh"),
        )
        .unwrap();
        run_git(&work, &["add", "scripts/ssikssik_git_download.sh"]);
        fs::write(work.join("file.txt"), "v1\n").unwrap();
        run_git(&work, &["add", "file.txt"]);
        run_git(&work, &["commit", "-m", "v1"]);
        run_git(&work, &["push", "-u", "origin", "ssikssik-rust"]);
        let c1 = run_git(&work, &["rev-parse", "HEAD"]);

        run_git(
            temp.path(),
            &[
                "clone",
                "-b",
                "ssikssik-rust",
                remote.to_str().unwrap(),
                device.to_str().unwrap(),
            ],
        );

        fs::write(work.join("file.txt"), "v2\n").unwrap();
        run_git(&work, &["add", "file.txt"]);
        run_git(&work, &["commit", "-m", "v2"]);
        let c2 = run_git(&work, &["rev-parse", "HEAD"]);

        fs::write(work.join("file.txt"), "v3\n").unwrap();
        run_git(&work, &["add", "file.txt"]);
        run_git(&work, &["commit", "-m", "v3"]);
        run_git(&work, &["push", "origin", "ssikssik-rust"]);

        let bin = device.join("rust/bin");
        fs::create_dir_all(&bin).unwrap();
        fs::write(device.join("rust/runtime-manifest.json"), b"{}\n").unwrap();
        let installer = bin.join("openpilot-runtime-install");
        let log_file = temp.path().join("installer.log");

        // 1. No prebuilt commit ready -> returns ok without invoking --stage-update or reboot.
        fs::write(
            &installer,
            format!(
                "#!/bin/sh\nprintf '%s\\n' \"$*\" >> '{}'\nif [ \"$1\" = \"--resolve-prebuilt\" ]; then exit 0; fi\nexit 99\n",
                log_file.display()
            ),
        )
        .unwrap();
        fs::set_permissions(&installer, fs::Permissions::from_mode(0o755)).unwrap();

        let (_stop_tx, ctx) = make_context(temp.path(), &device, &launcher);
        let reply = super::run(&ctx).await.unwrap();
        assert_eq!(reply.status, 200);
        assert_eq!(reply.value.get("staged"), &Value::Bool(false));
        assert_eq!(reply.value.get("reboot_required"), &Value::Bool(false));
        assert!(reply.value.get("staged_commit").text_eq(&c1));
        let state = crate::git_state::Store::new(temp.path().join("state"));
        assert!(!state.reboot_pending());
        assert_eq!(
            reply.value.get("update_summary").get("updated"),
            &Value::Bool(false)
        );
        let recorded = fs::read_to_string(&log_file).unwrap();
        assert!(!recorded.contains("--stage-update"), "{recorded}");

        // 2. Tip c3 still building, c2 prebuilt -> invokes --stage-update with --target c2.
        fs::write(&log_file, "").unwrap();
        fs::write(
            &installer,
            format!(
                "#!/bin/sh\nprintf '%s\\n' \"$*\" >> '{}'\nif [ \"$1\" = \"--resolve-prebuilt\" ]; then printf '%s\\n' '{}'; exit 0; fi\necho 'Complete native source/package update staged'\n",
                log_file.display(),
                c2
            ),
        )
        .unwrap();
        fs::set_permissions(&installer, fs::Permissions::from_mode(0o755)).unwrap();

        let reply = super::run(&ctx).await.unwrap();
        assert_eq!(reply.status, 200);
        assert_eq!(reply.value.get("staged"), &Value::Bool(true));
        assert_eq!(reply.value.get("reboot_required"), &Value::Bool(true));
        assert!(reply.value.get("staged_commit").text_eq(&c2));
        assert!(state.reboot_pending());
        assert_eq!(
            reply.value.get("update_summary").get("updated"),
            &Value::Bool(true)
        );
        let recorded = fs::read_to_string(&log_file).unwrap();
        assert!(
            recorded.contains(&format!(
                "--stage-update --root {} --target {c2} --ff-only",
                device.display()
            )),
            "{recorded}"
        );

        // After reboot the newest usable prebuilt can still be c2.
        run_git(&device, &["merge", "--ff-only", &c2]);
        let previous = Value::object([("git_pull_boot_id", Value::text("previous-boot"))]);
        assert!(state.write(&previous));
        let current = super::run(&ctx).await.unwrap();
        assert_eq!(current.value.get("reboot_required"), &Value::Bool(false));
        assert!(!state.reboot_pending());
    }

    #[tokio::test]
    async fn onroad_manual_pull_and_apply_allowed_while_other_git_actions_stay_blocked() {
        let launcher = launcher_path();
        assert!(launcher.is_file());
        let temp = tempfile::tempdir().unwrap();
        let source = temp.path().join("source");
        let device = temp.path().join("device");
        fs::create_dir(&source).unwrap();
        let git = |args: &[&str]| run_git(&source, args);
        git(&["init", "-b", "ssikssik-rust"]);
        git(&["config", "uploadpack.allowFilter", "true"]);
        git(&["config", "uploadpack.allowReachableSHA1InWant", "true"]);
        git(&["config", "user.name", "Test"]);
        git(&["config", "user.email", "test@example.com"]);
        git(&["config", "commit.gpgsign", "false"]);
        fs::create_dir(source.join("scripts")).unwrap();
        fs::write(
            source.join("scripts/ssikssik_git_download.sh"),
            include_bytes!("../../../../../scripts/ssikssik_git_download.sh"),
        )
        .unwrap();
        git(&["add", "scripts/ssikssik_git_download.sh"]);
        git(&["commit", "-m", "base"]);
        let base = git(&["rev-parse", "HEAD"]);
        let url = format!("file://{}", source.display());
        run_git(temp.path(), &["clone", "--depth=1", &url, "device"]);
        fs::write(source.join("model.bin"), vec![1u8; 300_000]).unwrap();
        let dir = "openpilot/selfdrive/modeld/parallax/reality";
        let reality = source.join(dir);
        fs::create_dir_all(&reality).unwrap();
        fs::write(reality.join("view.bin"), b"native").unwrap();
        fs::write(reality.join("view.npz"), vec![3u8; 300_000]).unwrap();
        fs::write(
            reality.join("programs_3b989fece30d5def.pkl.zst"),
            vec![4u8; 300_000],
        )
        .unwrap();
        git(&["add", "-f", "--", "model.bin", dir]);
        git(&["commit", "-m", "ready", "-m", "Ready changes"]);
        let ready = git(&["rev-parse", "HEAD"]);
        fs::write(source.join("model.bin"), vec![2u8; 300_000]).unwrap();
        git(&["add", "model.bin"]);
        git(&["commit", "-m", "building"]);
        let tip = git(&["rev-parse", "HEAD"]);

        let bin = device.join("rust/bin");
        fs::create_dir_all(&bin).unwrap();
        fs::write(device.join("rust/runtime-manifest.json"), b"{}\n").unwrap();
        let installer = bin.join("openpilot-runtime-install");

        let run_action = |body: Value, offroad: bool, onroad: bool| {
            let (stop, mut ctx) = make_context(temp.path(), &device, &launcher);
            let p = ctx.config.params.as_ref().unwrap();
            p.put_bool("IsOffroad", offroad).unwrap();
            p.put_bool("IsOnroad", onroad).unwrap();
            async move {
                let _keep = stop;
                super::super::dispatch::run(&mut ctx, &body).await.unwrap()
            }
        };

        // 1. Set confirmed onroad state: other git actions & rebuild stay 409 OFFROAD_REQUIRED.
        let params = openpilot_params::Params::open(&temp.path().join("params"), "d").unwrap();
        for action in [
            "git_sync",
            "git_reset",
            "git_checkout",
            "git_branch_list",
            "rebuild_all",
        ] {
            let reply = run_action(
                Value::object([("action", Value::text(action))]),
                false,
                true,
            )
            .await;
            assert_eq!(reply.status, 409, "{action}");
            assert_eq!(
                reply.value.get("error").string().ok().as_deref(),
                Some(super::super::download::OFFROAD_REQUIRED),
                "{action}"
            );
        }

        // 2a. Onroad git_download when NO prebuilt commit is ready returns behind=0 + prebuilt_pending.
        fs::write(
            &installer,
            "#!/bin/sh\nif [ \"$1\" = \"--resolve-prebuilt\" ]; then exit 0; fi\nexit 99\n",
        )
        .unwrap();
        fs::set_permissions(&installer, fs::Permissions::from_mode(0o755)).unwrap();
        let pending_dl = run_action(
            Value::object([("action", Value::text("git_download"))]),
            false,
            true,
        )
        .await;
        assert_eq!(pending_dl.status, 200, "{:?}", pending_dl.value.encode());
        assert_eq!(pending_dl.value.get("downloaded_head"), &Value::text(&base));
        assert_eq!(pending_dl.value.get("behind"), &Value::integer(0));
        assert_eq!(pending_dl.value.get("prebuilt_pending"), &Value::Bool(true));
        let service = read_status(&device);
        assert!(service.get(true).await.unwrap().download.is_none());

        let unbuilt = run_action(
            Value::object([
                ("action", Value::text("git_apply_reboot")),
                ("target", Value::text(&tip)),
            ]),
            false,
            true,
        )
        .await;
        assert_eq!(unbuilt.status, 409, "{:?}", unbuilt.value);
        assert!(
            unbuilt
                .value
                .get("error")
                .string()
                .unwrap()
                .contains("사전빌드"),
            "{:?}",
            unbuilt.value
        );
        assert!(!params.get_bool("DoReboot").unwrap());

        // 2b. Tip building, ancestor `ready` prebuilt -> git_download returns `ready` (count 1) + prebuilt_pending.
        fs::write(
            &installer,
            format!(
                "#!/bin/sh\nif [ \"$1\" = \"--resolve-prebuilt\" ]; then printf '%s\\n' '{}'; exit 0; fi\necho 'staged'\n",
                ready
            ),
        )
        .unwrap();
        fs::set_permissions(&installer, fs::Permissions::from_mode(0o755)).unwrap();
        let dl_reply = run_action(
            Value::object([("action", Value::text("git_download"))]),
            false,
            true,
        )
        .await;
        assert_eq!(dl_reply.status, 200, "{:?}", dl_reply.value.encode());
        assert_eq!(dl_reply.value.get("downloaded_head"), &Value::text(&ready));
        assert_eq!(dl_reply.value.get("behind"), &Value::integer(1));
        assert_eq!(dl_reply.value.get("prebuilt_pending"), &Value::Bool(true));

        let offline = temp.path().join("offline");
        fs::rename(&source, &offline).unwrap();
        let request = hyper::Request::get(format!(
            "/api/tools/git_status?preview=downloaded&target={ready}"
        ))
        .body(())
        .unwrap();
        let store = crate::git_state::Store::new(temp.path().into());
        let response = crate::tools_git_status::handle(&request, &service, &store).await;
        assert_eq!(response.status(), hyper::StatusCode::OK);
        let (count, commits) = service
            .downloaded_commits(&ready, 0)
            .await
            .unwrap()
            .unwrap();
        assert_eq!(count, 1);
        assert_eq!(commits[0].subject, "ready");
        assert_eq!(commits[0].body, "Ready changes");
        assert!(service.downloaded_commits(&tip, 0).await.unwrap().is_none());
        fs::rename(&offline, &source).unwrap();

        // Only the actual prebuilt was offered, not the downloaded raw tip.
        let status = service.get(true).await.unwrap();
        assert_eq!(status.download, Some((ready.clone(), true)));
        assert_eq!(status.behind, 1);
        let commits = service.pending_commits(&status, &0.into()).await.unwrap();
        assert_eq!(commits.len(), 1);
        assert_eq!(commits[0].subject, "building");
        assert!(!params.get_bool("DoReboot").unwrap());

        // 3a. git_apply_reboot imports and stages prebuilt ancestor `ready` behind unbuilt remote tip.
        let applied = run_action(
            Value::object([
                ("action", Value::text("git_apply_reboot")),
                ("target", Value::text(&ready)),
            ]),
            false,
            true,
        )
        .await;
        assert_eq!(applied.status, 200, "{:?}", applied.value.encode());
        assert_eq!(applied.value.get("staged_commit"), &Value::text(&ready));
        assert!(params.get_bool("DoReboot").unwrap());

        let missing = |sha: &str| {
            run_git(
                &device,
                &[
                    "rev-list",
                    "--objects",
                    "--missing=print",
                    "--no-object-names",
                    &format!("{sha}^{{tree}}"),
                ],
            )
            .lines()
            .filter(|line| line.starts_with('?'))
            .count()
        };
        assert_eq!(missing(&ready), 2);
        assert_eq!(
            run_git(&device, &["cat-file", "-s", &format!("{ready}:model.bin")]),
            "300000"
        );

        // 3b. git_apply_reboot given unbuilt tip also falls back to latest prebuilt ancestor `ready`.
        params.put_bool("DoReboot", false).unwrap();
        let applied_fallback = run_action(
            Value::object([
                ("action", Value::text("git_apply_reboot")),
                ("target", Value::text(&tip)),
            ]),
            false,
            true,
        )
        .await;
        assert_eq!(
            applied_fallback.status,
            200,
            "{:?}",
            applied_fallback.value.encode()
        );
        assert_eq!(
            applied_fallback.value.get("staged_commit"),
            &Value::text(&ready)
        );
        assert!(params.get_bool("DoReboot").unwrap());

        assert_eq!(missing(&ready), 2);
        assert_eq!(missing(&tip), 3);

        // 4. A new tip invalidates the cache and exercises the direct fetch.
        // Before the first merge, even this small unbuilt file stays remote.
        fs::write(source.join("pending.txt"), b"not yet built").unwrap();
        git(&["add", "--", "pending.txt"]);
        git(&["commit", "-m", "another pending change"]);
        let pending = git(&["rev-parse", "HEAD"]);
        params.put_bool("DoReboot", false).unwrap();
        let pull_reply = run_action(
            Value::object([("action", Value::text("git_pull"))]),
            false,
            true,
        )
        .await;
        assert_eq!(pull_reply.status, 200);
        assert_eq!(pull_reply.value.get("staged"), &Value::Bool(true));
        assert_eq!(pull_reply.value.get("reboot_required"), &Value::Bool(true));

        assert_eq!(missing(&pending), 4);
        assert_eq!(missing(&tip), 3);
        assert_eq!(run_git(&device, &["rev-parse", "HEAD"]), base);

        // 5. Unknown/contradictory flags still block git_pull, git_apply_reboot, and reboot(after_git_pull).
        for body in [
            Value::object([("action", Value::text("git_pull"))]),
            Value::object([
                ("action", Value::text("git_apply_reboot")),
                ("target", Value::text(&tip)),
            ]),
            Value::object([
                ("action", Value::text("reboot")),
                ("after_git_pull", Value::Bool(true)),
            ]),
        ] {
            let reply = run_action(body, true, true).await;
            assert_eq!(reply.status, 409);
            assert_eq!(
                reply.value.get("error").string().ok().as_deref(),
                Some(super::super::download::ROAD_STATE_REQUIRED)
            );
        }
    }
}
