#[path = "../../runtime-installer/src/prebuilt_source.rs"]
mod prebuilt_source;

use crate::{
    agnos::Agnos,
    params::Params,
    paths::Paths,
    process::{args, Commands},
    report, Error,
};
use chrono::{DateTime, Utc};
use indexmap::IndexMap;
use openpilot_hardware_info::HardwareInfo;
use openpilot_logging::producer::Logger;
use openpilot_timed::clock::Clock;
use std::path::Path;

pub struct Context<'a> {
    pub paths: &'a Paths,
    pub commands: &'a mut dyn Commands,
    pub hardware: &'a dyn HardwareInfo,
    pub agnos: &'a mut dyn Agnos,
    pub clock: &'a dyn Clock,
    pub logger: &'a mut Logger,
    pub is_agnos: bool,
}
impl Context<'_> {
    pub fn now(&self) -> Result<DateTime<Utc>, Error> {
        let nanos = self.clock.wall_nanos()?;
        DateTime::from_timestamp(
            i64::try_from(nanos / 1_000_000_000)
                .map_err(|_| Error::Contract("wall clock range"))?,
            ((nanos % 1_000_000_000) / 1000 * 1000) as u32,
        )
        .ok_or(Error::Contract("wall clock range"))
    }
}
pub struct Updater<'a> {
    pub params: Params,
    pub context: Context<'a>,
    pub branches: IndexMap<String, Option<String>>,
    pub has_internet: bool,
    default_none: bool,
}
impl<'a> Updater<'a> {
    pub fn new(params: Params, context: Context<'a>) -> Self {
        Self {
            params,
            context,
            branches: IndexMap::new(),
            has_internet: false,
            default_none: false,
        }
    }
    pub fn target_branch(&mut self) -> Result<String, Error> {
        let branch = match self
            .params
            .text("UpdaterTargetBranch", self.context.logger)?
        {
            Some(branch) => branch,
            None => self.get_branch(&self.context.paths.base.clone())?,
        };
        Ok(
            if self.context.hardware.get_device_type()? == "tizi" && branch == "release3" {
                "release-tizi".into()
            } else {
                branch
            },
        )
    }
    fn branch_hash(&mut self, branch: &str) -> Option<String> {
        self.branches
            .entry(branch.into())
            .or_insert_with(|| {
                if self.default_none {
                    None
                } else {
                    Some(String::new())
                }
            })
            .clone()
    }
    pub fn get_branch(&mut self, path: &Path) -> Result<String, Error> {
        Ok(self
            .context
            .commands
            .run(
                &args(&["git", "rev-parse", "--abbrev-ref", "HEAD"]),
                Some(path),
            )?
            .trim_end()
            .into())
    }
    pub fn get_commit_hash(&mut self, path: &Path) -> Result<String, Error> {
        Ok(self
            .context
            .commands
            .run(&args(&["git", "rev-parse", "HEAD"]), Some(path))?
            .trim_end()
            .into())
    }
    pub fn update_ready(&mut self) -> Result<bool, Error> {
        let finalized = self.context.paths.finalized();
        if !crate::common::get_consistent_flag(&finalized) {
            return Ok(false);
        }
        let ready_path = finalized.join(".runtime-update-ready.json");
        match std::fs::symlink_metadata(&ready_path) {
            Ok(_) => {
                let Some(ready) = crate::common::read_standalone_ready(&finalized) else {
                    return Ok(false);
                };
                let base = self.context.paths.base.clone();
                let current_hash = self.get_commit_hash(&base)?;
                if ready.previous_commit != current_hash {
                    return Ok(false);
                }
                let staged_hash = match self.get_commit_hash(&finalized) {
                    Ok(hash) => hash,
                    Err(Error::Command { .. }) => return Ok(false),
                    Err(error) => return Err(error),
                };
                if staged_hash != ready.target_commit {
                    return Ok(false);
                }
                let current_branch = self.get_branch(&base)?;
                let staged_branch = match self.get_branch(&finalized) {
                    Ok(branch) => branch,
                    Err(Error::Command { .. }) => return Ok(false),
                    Err(error) => return Err(error),
                };
                return Ok(ready.target_commit != current_hash || staged_branch != current_branch);
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => return Err(error.into()),
        }
        let base = self.context.paths.base.clone();
        let current_hash = self.get_commit_hash(&base)?;
        let target = self.target_branch()?;
        let hash_mismatch = Some(current_hash) != self.branch_hash(&target);
        let current_branch = self.get_branch(&base)?;
        let target = self.target_branch()?;
        let branch_mismatch = current_branch != target;
        let staged_branch = self.get_branch(&finalized)?;
        let target = self.target_branch()?;
        Ok((hash_mismatch || branch_mismatch) && staged_branch == target)
    }
    pub fn update_available(&mut self) -> Result<bool, Error> {
        let merged = self.context.paths.merged();
        if !merged.is_dir() || self.branches.is_empty() {
            return Ok(false);
        }
        let current_hash = self.get_commit_hash(&merged)?;
        let target = self.target_branch()?;
        let hash_mismatch = Some(current_hash) != self.branch_hash(&target);
        let current_branch = self.get_branch(&merged)?;
        let target = self.target_branch()?;
        Ok(hash_mismatch || current_branch != target)
    }
    pub fn setup_git_options(&mut self, path: &Path) -> Result<(), Error> {
        for (key, value) in [
            ("core.trustctime", "false"),
            ("core.checkStat", "minimal"),
            ("protocol.version", "2"),
            ("gc.auto", "0"),
            ("gc.autoDetach", "false"),
        ] {
            self.context
                .commands
                .run(&args(&["git", "config", key, value]), Some(path))?;
        }
        Ok(())
    }
    fn is_prebuilt_runtime(&self) -> bool {
        let base = &self.context.paths.base;
        base.join("rust/runtime-manifest.json").is_file()
            && base.join("rust/bin/openpilot-runtime-install").is_file()
    }
    fn installer_path(&self) -> Result<String, Error> {
        self.context
            .paths
            .base
            .join("rust/bin/openpilot-runtime-install")
            .to_str()
            .map(str::to_owned)
            .ok_or(Error::Contract("non UTF8 installer path"))
    }
    pub fn check_for_update(&mut self) -> Result<(), Error> {
        report::info(self.context.logger, "checking for updates")?;
        let merged = self.context.paths.merged();
        self.has_internet = false;
        self.setup_git_options(&merged)?;
        let output = self.context.commands.run(
            &args(&["git", "ls-remote", "--heads", "origin"]),
            Some(&merged),
        )?;
        self.has_internet = true;
        self.branches.clear();
        self.default_none = true;
        for line in output.split('\n') {
            if let Some((hash, branch)) = remote_head(line) {
                self.branches.insert(branch.into(), Some(hash.into()));
            }
        }
        let current_branch = self.get_branch(&merged)?;
        let current_hash = self.get_commit_hash(&merged)?;
        let target = self.target_branch()?;
        let mut hash = self.branch_hash(&target);
        if self.is_prebuilt_runtime() && current_branch == target {
            if let Some(remote_sha) = hash.as_deref().filter(|sha| *sha != current_hash) {
                let installer = self.installer_path()?;
                let base = self.context.paths.base.clone();
                let ready = match self.context.commands.run(
                    &args(&[&installer, "--check-prebuilt", remote_sha]),
                    Some(&base),
                ) {
                    Ok(out) => is_hex_sha(out.trim()),
                    Err(error) => {
                        report::info(
                            self.context.logger,
                            &format!("prebuilt check unavailable for {}: {error}", short(remote_sha)),
                        )?;
                        false
                    }
                };
                if !ready {
                    report::info(
                        self.context.logger,
                        &format!(
                            "prebuilt runtime release not yet ready for {}",
                            short(remote_sha)
                        ),
                    )?;
                    self.branches
                        .insert(target.clone(), Some(current_hash.clone()));
                    hash = Some(current_hash.clone());
                }
            }
        }
        if current_branch != target || Some(&current_hash) != hash.as_ref() {
            report::info(
                self.context.logger,
                &format!(
                    "update available, {current_branch} ({}) -> {target} ({})",
                    short(&current_hash),
                    short(hash.as_deref().unwrap_or("None"))
                ),
            )?;
        } else {
            report::info(
                self.context.logger,
                &format!("up to date on {current_branch} ({})", short(&current_hash)),
            )?;
        }
        Ok(())
    }
    pub fn fetch_update(&mut self) -> Result<bool, Error> {
        report::info(
            self.context.logger,
            "attempting git fetch inside staging overlay",
        )?;
        self.params.put("UpdaterState", b"downloading...")?;
        if crate::common::read_standalone_ready(&self.context.paths.finalized()).is_none() {
            crate::common::set_consistent_flag(
                self.context.paths,
                &self.context.paths.finalized(),
                false,
            )?;
            self.params.put_bool("UpdateAvailable", false)?;
        }
        let merged = self.context.paths.merged();
        self.setup_git_options(&merged)?;
        self.context.commands.run(
            &args(&[
                "git",
                "config",
                "--replace-all",
                "remote.origin.fetch",
                "+refs/heads/*:refs/remotes/origin/*",
            ]),
            Some(&merged),
        )?;
        let branch = self.target_branch()?;
        let output = self
            .context
            .commands
            // Keep full commit/tree history for counts and prebuilt ancestor resolution,
            // while deferring blobs until checkout so intermediate builds are not downloaded.
            .run(
                &args(&["git", "fetch", "--filter=blob:none", "origin", &branch]),
                Some(&merged),
            )?;
        report::info(self.context.logger, &format!("git fetch success: {output}"))?;
        let checkout_target = if self.is_prebuilt_runtime() {
            let base = self.context.paths.base.clone();
            let base_branch = self.get_branch(&base)?;
            let base_head = self.get_commit_hash(&base)?;
            let fetched_tip = self
                .context
                .commands
                .run(
                    &args(&["git", "rev-parse", "--verify", "FETCH_HEAD^{commit}"]),
                    Some(&merged),
                )?
                .trim()
                .to_owned();
            if base_branch == branch && base_head == fetched_tip {
                fetched_tip
            } else {
                let installer = self.installer_path()?;
                let merged_str = merged
                    .to_str()
                    .ok_or(Error::Contract("non UTF8 merged overlay path"))?;
                let mut resolve_args = vec![
                    installer,
                    "--resolve-prebuilt".into(),
                    "--root".into(),
                    merged_str.to_owned(),
                    "--target".into(),
                    fetched_tip.clone(),
                ];
                if base_branch == branch {
                    resolve_args.push("--base".into());
                    resolve_args.push(base_head.clone());
                }
                let resolved = self
                    .context
                    .commands
                    .run(&resolve_args, Some(&base))?
                    .trim()
                    .to_owned();
                if resolved.is_empty() {
                    report::info(
                        self.context.logger,
                        &format!(
                            "waiting for prebuilt runtime release for {}; skipping finalize",
                            short(&fetched_tip)
                        ),
                    )?;
                    if base_branch == branch {
                        self.branches.insert(branch, Some(base_head));
                    }
                    return Ok(false);
                }
                if !is_hex_sha(&resolved) {
                    return Err(Error::Contract("unexpected prebuilt resolver output"));
                }
                self.branches.insert(branch.clone(), Some(resolved.clone()));
                resolved
            }
        } else {
            "FETCH_HEAD".into()
        };
        if self.is_prebuilt_runtime() && prebuilt_source::enabled(&branch) {
            // Do this only in the throwaway overlay, before checkout can
            // request missing blobs. Keep the previous program key excluded
            // while changing patterns, so it is never fetched just to delete it.
            let mut patterns = args(&["git", "sparse-checkout", "set", "--no-cone", "/*"]);
            for revision in [&checkout_target[..], "HEAD"] {
                let entries = self.context.commands.run(
                    &args(&["git", "ls-tree", revision, "--", prebuilt_source::REALITY]),
                    Some(&merged),
                )?;
                let excluded = prebuilt_source::exclusions(&entries);
                if revision == checkout_target && excluded.is_empty() {
                    break;
                }
                for name in excluded {
                    let pattern = format!("!/{name}");
                    if !patterns.contains(&pattern) {
                        patterns.push(pattern);
                    }
                }
            }
            if patterns.len() > 5 {
                self.context.commands.run(&patterns, Some(&merged))?;
            }
        }
        report::info(self.context.logger, "git reset in progress")?;
        let commands = [
            args(&[
                "git",
                "checkout",
                "--force",
                "--no-recurse-submodules",
                "-B",
                &branch,
                &checkout_target,
            ]),
            args(&[
                "git",
                "branch",
                "--set-upstream-to",
                &format!("origin/{branch}"),
            ]),
            args(&["git", "reset", "--hard"]),
            args(&["git", "clean", "-xdff"]),
            args(&["git", "submodule", "sync"]),
            args(&["git", "submodule", "update", "--init", "--recursive"]),
            args(&[
                "git",
                "submodule",
                "foreach",
                "--recursive",
                "git",
                "reset",
                "--hard",
            ]),
        ];
        let mut outputs = Vec::new();
        for command in commands {
            outputs.push(self.context.commands.run(&command, Some(&merged))?);
        }
        report::info(
            self.context.logger,
            &format!("git reset success: {}", outputs.join("\n")),
        )?;
        if self.context.is_agnos {
            self.handle_agnos_update()?;
        }
        self.params.put("UpdaterState", b"finalizing update...")?;
        self.finalize_update()?;
        report::info(self.context.logger, "finalize success!")?;
        Ok(true)
    }
}
fn short(value: &str) -> String {
    value.chars().take(7).collect()
}
fn is_hex_sha(value: &str) -> bool {
    value.len() == 40
        && value
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
}
pub fn remote_head(line: &str) -> Option<(&str, &str)> {
    let line = line.trim_matches(|c: char| c.is_whitespace() || matches!(c, '\x1c'..='\x1f'));
    let (hash, rest) =
        line.split_once(|c: char| c.is_whitespace() || matches!(c, '\x1c'..='\x1f'))?;
    if !(5..=40).contains(&hash.len())
        || !hash
            .bytes()
            .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c))
    {
        return None;
    }
    let branch = rest
        .trim_start_matches(|c: char| c.is_whitespace() || matches!(c, '\x1c'..='\x1f'))
        .strip_prefix("refs/heads/")?;
    if matches!(branch, "release2" | "release2-staging") {
        return None;
    }
    Some((hash, branch))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::{
        self,
        test_support::{
            test_env, write_ready_marker, FakeAgnos, FakeClock, FakeCommands, FakeHardware,
        },
    };
    use std::{fs, os::unix::fs::symlink};

    fn check_standalone_ready(
        base_hash: &str,
        base_branch: &str,
        staged_hash: &str,
        staged_branch: &str,
        setup_finalized: impl FnOnce(&Path),
    ) -> bool {
        let temp = tempfile::tempdir().unwrap();
        let (paths, params, mut logger) = test_env(temp.path());
        let finalized = paths.finalized();
        fs::create_dir_all(&finalized).unwrap();
        common::set_consistent_flag(&paths, &finalized, true).unwrap();
        setup_finalized(&finalized);

        let base_path = paths.base.clone();
        let finalized_path = finalized.clone();
        let base_hash = base_hash.to_owned();
        let base_branch = base_branch.to_owned();
        let staged_hash = staged_hash.to_owned();
        let staged_branch = staged_branch.to_owned();
        let mut commands = FakeCommands::new(move |argv, cwd| {
            let is_finalized = cwd == Some(finalized_path.as_path());
            let is_base = cwd == Some(base_path.as_path());
            assert!(is_base || is_finalized, "unexpected cwd: {cwd:?}");
            match argv {
                [g, r, h] if g == "git" && r == "rev-parse" && h == "HEAD" => Ok(format!(
                    "{}\n",
                    if is_finalized {
                        &staged_hash
                    } else {
                        &base_hash
                    }
                )),
                [g, r, a, h]
                    if g == "git" && r == "rev-parse" && a == "--abbrev-ref" && h == "HEAD" =>
                {
                    Ok(format!(
                        "{}\n",
                        if is_finalized {
                            &staged_branch
                        } else {
                            &base_branch
                        }
                    ))
                }
                _ => panic!("unexpected command: {argv:?}"),
            }
        });
        let hardware = FakeHardware::new("mici", Some("20.8"));
        let clock = FakeClock::default();
        let mut agnos = FakeAgnos::default();
        let mut updater = Updater::new(
            params,
            Context {
                paths: &paths,
                commands: &mut commands,
                hardware: &hardware,
                agnos: &mut agnos,
                clock: &clock,
                logger: &mut logger,
                is_agnos: false,
            },
        );
        updater.update_ready().unwrap()
    }

    #[test]
    fn update_ready_validates_standalone_ready_markers() {
        let old = "1".repeat(40);
        let new = "2".repeat(40);
        let other = "3".repeat(40);

        // Valid commit update on same branch -> ready.
        assert!(check_standalone_ready(&old, "main", &new, "main", |dir| {
            write_ready_marker(dir, &old, &new, "abc123");
        }));

        // Valid same-commit branch switch -> ready.
        assert!(check_standalone_ready(&old, "main", &old, "next", |dir| {
            write_ready_marker(dir, &old, &old, "abc123");
        }));

        // Up-to-date marker (same commit AND same branch) -> rejected.
        assert!(!check_standalone_ready(&old, "main", &old, "main", |dir| {
            write_ready_marker(dir, &old, &old, "abc123");
        }));

        // Stale marker (previous_commit != current BASEDIR HEAD) -> rejected.
        assert!(!check_standalone_ready(&other, "main", &new, "main", |dir| {
            write_ready_marker(dir, &old, &new, "abc123");
        }));

        // Corrupt / truncated JSON -> rejected.
        assert!(!check_standalone_ready(&old, "main", &new, "main", |dir| {
            fs::write(dir.join(".runtime-update-ready.json"), b"{\"schema\":1").unwrap();
        }));

        // Invalid schema version -> rejected.
        assert!(!check_standalone_ready(&old, "main", &new, "main", |dir| {
            let bad = serde_json::json!({
                "schema": 2,
                "previous_commit": old,
                "target_commit": new,
                "nonce": "abc123",
            });
            fs::write(
                dir.join(".runtime-update-ready.json"),
                serde_json::to_vec(&bad).unwrap(),
            )
            .unwrap();
        }));

        // Finalized HEAD mismatch with marker target_commit -> rejected.
        assert!(!check_standalone_ready(&old, "main", &other, "main", |dir| {
            write_ready_marker(dir, &old, &new, "abc123");
        }));

        // Symlinked ready marker -> rejected.
        assert!(!check_standalone_ready(&old, "main", &new, "main", |dir| {
            let real = dir.join("real.json");
            let json = serde_json::json!({
                "schema": 1,
                "previous_commit": old,
                "target_commit": new,
                "nonce": "abc123",
            });
            fs::write(&real, serde_json::to_vec(&json).unwrap()).unwrap();
            symlink(&real, dir.join(".runtime-update-ready.json")).unwrap();
        }));

        // Missing .overlay_consistent flag -> rejected even with valid marker.
        assert!(!check_standalone_ready(&old, "main", &new, "main", |dir| {
            write_ready_marker(dir, &old, &new, "abc123");
            fs::remove_file(dir.join(".overlay_consistent")).unwrap();
        }));
    }

    #[test]
    fn fetch_update_waits_for_prebuilt_or_checks_out_latest_prebuilt_ancestor() {
        let c1 = "1".repeat(40);
        let c2 = "2".repeat(40);
        let c3 = "3".repeat(40);

        for (resolved, expect_finalize, expected_checkout) in [
            (String::new(), false, None),
            (c2.clone(), true, Some(c2.clone())),
        ] {
            let temp = tempfile::tempdir().unwrap();
            let (paths, params, mut logger) = test_env(temp.path());
            fs::create_dir_all(paths.base.join("rust/bin")).unwrap();
            fs::write(paths.base.join("rust/runtime-manifest.json"), b"{}\n").unwrap();
            fs::write(paths.base.join("rust/bin/openpilot-runtime-install"), b"").unwrap();
            fs::create_dir_all(paths.merged()).unwrap();

            let c1_clone = c1.clone();
            let c3_clone = c3.clone();
            let resolved_clone = resolved.clone();
            let merged_path = paths.merged();
            let mut commands = FakeCommands::new(move |argv, cwd| {
                if argv.get(1).is_some_and(|op| op == "ls-tree") {
                    assert_eq!(cwd, Some(merged_path.as_path()));
                    let key = if argv[2] == "HEAD" {
                        "0123456789abcdef"
                    } else {
                        "3b989fece30d5def"
                    };
                    let dir = prebuilt_source::REALITY;
                    return Ok(format!(
                        "100644 blob abc\t{dir}view.bin\n100644 blob abc\t{dir}view.npz\n100644 blob abc\t{dir}programs_{key}.pkl.zst\n"
                    ));
                }
                if argv.iter().any(|a| a == "--resolve-prebuilt") {
                    return Ok(if resolved_clone.is_empty() {
                        String::new()
                    } else {
                        format!("{resolved_clone}\n")
                    });
                }
                if argv == ["git", "rev-parse", "--abbrev-ref", "HEAD"] {
                    return Ok("ssikssik-rust\n".into());
                }
                if argv == ["git", "rev-parse", "HEAD"] {
                    return Ok(format!("{c1_clone}\n"));
                }
                if argv == ["git", "rev-parse", "--verify", "FETCH_HEAD^{commit}"] {
                    return Ok(format!("{c3_clone}\n"));
                }
                if argv == ["git", "rev-parse", "--verify", "HEAD^{commit}"]
                    && cwd == Some(merged_path.as_path())
                {
                    return Ok(format!("{resolved_clone}\n"));
                }
                Ok(String::new())
            });
            let hardware = FakeHardware::new("mici", Some("20.8"));
            let clock = FakeClock::default();
            let mut agnos = FakeAgnos::default();
            let mut updater = Updater::new(
                params,
                Context {
                    paths: &paths,
                    commands: &mut commands,
                    hardware: &hardware,
                    agnos: &mut agnos,
                    clock: &clock,
                    logger: &mut logger,
                    is_agnos: false,
                },
            );
            let fetched = updater.fetch_update().unwrap();
            assert_eq!(fetched, expect_finalize);
            let branch_val = updater.branches.get("ssikssik-rust").cloned().flatten();
            drop(updater);

            assert!(commands.calls.iter().any(|(argv, _)| {
                argv == &args(&["git", "fetch", "--filter=blob:none", "origin", "ssikssik-rust"])
            }));

            let stage_call = commands
                .calls
                .iter()
                .find(|(argv, _)| argv.iter().any(|arg| arg == "--stage-update"));
            assert_eq!(stage_call.is_some(), expect_finalize);
            let sparse = commands
                .calls
                .iter()
                .position(|(argv, _)| argv.get(1).is_some_and(|op| op == "sparse-checkout"));
            assert_eq!(sparse.is_some(), expect_finalize);
            if let Some(index) = sparse {
                let (cmd, cwd) = &commands.calls[index];
                assert_eq!(cwd.as_deref(), Some(paths.merged().as_path()));
                let dir = prebuilt_source::REALITY;
                assert_eq!(
                    cmd,
                    &args(&[
                        "git",
                        "sparse-checkout",
                        "set",
                        "--no-cone",
                        "/*",
                        &format!("!/{dir}view.npz"),
                        &format!("!/{dir}programs_3b989fece30d5def.pkl.zst"),
                        &format!("!/{dir}programs_0123456789abcdef.pkl.zst"),
                    ])
                );
                assert!(commands.calls[index + 1..]
                    .iter()
                    .any(|(argv, _)| argv.get(1).is_some_and(|op| op == "checkout")));
            }
            if let Some(expected) = expected_checkout {
                assert_eq!(branch_val.as_deref(), Some(expected.as_str()));
                let checkout_call = commands
                    .calls
                    .iter()
                    .find(|(argv, _)| {
                        argv.first().map(String::as_str) == Some("git")
                            && argv.get(1).map(String::as_str) == Some("checkout")
                    })
                    .expect("expected git checkout");
                assert_eq!(checkout_call.0.last().map(String::as_str), Some(expected.as_str()));
            } else {
                assert_eq!(branch_val.as_deref(), Some(c1.as_str()));
                assert!(
                    !commands.calls.iter().any(|(argv, _)| {
                        argv.first().map(String::as_str) == Some("git")
                            && argv.get(1).map(String::as_str) == Some("checkout")
                    }),
                    "must not checkout unbuilt commit"
                );
            }
        }
    }

    #[test]
    fn check_for_update_hides_unbuilt_remote_tip_on_prebuilt_runtime() {
        let c1 = "1".repeat(40);
        let c2 = "2".repeat(40);
        for (check_output, expect_available) in [(String::new(), false), (format!("{c2}\n"), true)] {
            let temp = tempfile::tempdir().unwrap();
            let (paths, params, mut logger) = test_env(temp.path());
            fs::create_dir_all(paths.base.join("rust/bin")).unwrap();
            fs::write(paths.base.join("rust/runtime-manifest.json"), b"{}\n").unwrap();
            fs::write(paths.base.join("rust/bin/openpilot-runtime-install"), b"").unwrap();
            fs::create_dir_all(paths.merged()).unwrap();

            let c1_clone = c1.clone();
            let c2_clone = c2.clone();
            let mut commands = FakeCommands::new(move |argv, _| {
                if argv.iter().any(|a| a == "--check-prebuilt") {
                    return Ok(check_output.clone());
                }
                if argv == ["git", "ls-remote", "--heads", "origin"] {
                    return Ok(format!("{c2_clone}\trefs/heads/ssikssik-rust\n"));
                }
                if argv == ["git", "rev-parse", "--abbrev-ref", "HEAD"] {
                    return Ok("ssikssik-rust\n".into());
                }
                if argv == ["git", "rev-parse", "HEAD"] {
                    return Ok(format!("{c1_clone}\n"));
                }
                Ok(String::new())
            });
            let hardware = FakeHardware::new("mici", Some("20.8"));
            let clock = FakeClock::default();
            let mut agnos = FakeAgnos::default();
            let mut updater = Updater::new(
                params,
                Context {
                    paths: &paths,
                    commands: &mut commands,
                    hardware: &hardware,
                    agnos: &mut agnos,
                    clock: &clock,
                    logger: &mut logger,
                    is_agnos: false,
                },
            );
            updater.check_for_update().unwrap();
            assert_eq!(updater.update_available().unwrap(), expect_available);
        }
    }
}
