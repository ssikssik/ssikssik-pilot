use super::{
    commands::{git, Options},
    text,
    upstream::{self, Selection},
    Failure, Repository,
};
use std::collections::HashMap;

pub(super) struct RepairOptions<'a> {
    pub remote: Option<&'a str>,
    pub upstream: bool,
    pub allow_onroad: bool,
    pub status_file: &'a str,
}

pub(super) fn run(
    repository: &Repository<'_>,
    options: RepairOptions<'_>,
    messages: &mut Vec<String>,
) -> Result<Option<String>, Failure> {
    let branch = git(
        repository,
        &["symbolic-ref", "--quiet", "--short", "HEAD"],
        Options {
            allowed: &[0, 1],
            ..Options::default()
        },
    )?;
    let configured_remote = if branch.is_empty() {
        String::new()
    } else {
        git(
            repository,
            &["config", "--get", &format!("branch.{branch}.remote")],
            Options {
                allowed: &[0, 1],
                ..Options::default()
            },
        )?
    };
    let remotes = text::lines(&git(repository, &["remote"], Options::default())?);
    let selected = options
        .remote
        .filter(|value| !value.is_empty())
        .unwrap_or_else(|| {
            if !configured_remote.is_empty() {
                &configured_remote
            } else if remotes.iter().any(|value| value == "origin") {
                "origin"
            } else {
                ""
            }
        });
    if selected == "." {
        return Ok(Some("Git configuration: local upstream preserved.".into()));
    }
    if selected.is_empty() && remotes.is_empty() {
        return Ok(Some("Git configuration: no remote configured.".into()));
    }
    if !remotes.iter().any(|value| value == selected) {
        return Err(Failure::Caught(
            "Current Git remote is missing; select the intended repository before retrying.".into(),
        ));
    }
    messages.push(format!("Checking Git configuration for {selected}."));
    let (runner, params) = repository.manual.ok_or_else(|| {
        Failure::Caught(
            if options.allow_onroad {
                "A manual update request is required."
            } else {
                "A manual update request in offroad mode is required."
            }
            .into(),
        )
    })?;
    // Configuration repair runs in spawn_blocking. Supervise both remote
    // commands so timeout (or ignition for offroad-only actions) stops Git's helpers.
    let transfer = |args: &[&str], timeout| {
        let argv = args.iter().copied().map(str::to_owned).collect::<Vec<_>>();
        let handle = tokio::runtime::Handle::current();
        let done = if options.allow_onroad {
            handle.block_on(crate::tools::download::run_with_mode(
                runner,
                params,
                &argv,
                timeout,
                true,
                Some(options.status_file),
            ))
        } else {
            handle.block_on(crate::tools::download::run(runner, params, &argv, timeout))
        }
        .map_err(|error| {
            use crate::tools::runner::Failure::Timeout;
            let message = match (&error, args) {
                (Timeout, ["git", "fetch", ..]) => {
                    crate::tools::download::DOWNLOAD_TIMEOUT.to_owned()
                }
                (Timeout, ["git", "ls-remote", ..]) => {
                    "Git 저장소 응답 시간이 초과됐습니다. 네트워크를 확인해 주세요.".to_owned()
                }
                _ => error.to_string(),
            };
            Failure::Caught(message)
        })?;
        if done.code != 0 {
            return Err(Failure::Caught(done.output));
        }
        Ok(done.output)
    };
    let advertised = transfer(&["git", "ls-remote", "--heads", "--", selected], 15)?;
    let mut heads = HashMap::new();
    for line in text::lines(&advertised) {
        let parts: Vec<_> = line
            .split(text::whitespace)
            .filter(|value| !value.is_empty())
            .collect();
        if let [head, reference] = parts.as_slice() {
            if let Some(branch) = reference.strip_prefix("refs/heads/") {
                heads.insert(branch.to_owned(), (*head).to_owned());
            }
        }
    }
    let selection = Selection {
        branch: &branch,
        configured_remote: &configured_remote,
        remote: selected,
        heads: &heads,
    };
    let prepared = upstream::choose(repository, &selection, options.upstream)?;
    let key = format!("remote.{selected}.fetch");
    let specs = text::lines(&git(
        repository,
        &["config", "--get-all", &key],
        Options {
            allowed: &[0, 1],
            ..Options::default()
        },
    )?);
    let local_specs = text::lines(&git(
        repository,
        &["config", "--local", "--get-all", &key],
        Options {
            allowed: &[0, 1],
            ..Options::default()
        },
    )?);
    let mut obsolete = Vec::new();
    for spec in &specs {
        let source = spec
            .strip_prefix('+')
            .unwrap_or(spec)
            .split(':')
            .next()
            .unwrap_or("");
        if let Some(branch) = source.strip_prefix("refs/heads/") {
            if !source.contains('*') && !heads.contains_key(branch) {
                if !local_specs.contains(spec) {
                    return Err(Failure::Caught(format!("Obsolete fetch ref {source} is inherited from outside this checkout; its source config must be corrected.")));
                }
                if !obsolete.contains(spec) {
                    obsolete.push(spec.clone());
                }
            }
        }
    }
    for spec in obsolete {
        git(
            repository,
            &[
                "config",
                "--local",
                "--fixed-value",
                "--unset-all",
                &key,
                &spec,
            ],
            Options::default(),
        )?;
        messages.push(format!("Removed obsolete fetch ref: {spec}"));
    }
    let wildcard = format!("+refs/heads/*:refs/remotes/{selected}/*");
    if !specs.contains(&wildcard) {
        git(
            repository,
            &["config", "--local", "--add", &key, &wildcard],
            Options::default(),
        )?;
        messages.push(format!("Enabled remote branch tracking for {selected}."));
    }
    if !options.upstream {
        messages.push("Git configuration verified.".into());
        return Ok(None);
    }
    if prepared.target.is_empty() {
        return Err(Failure::Caught(
            "Select a branch before downloading updates.".into(),
        ));
    }
    let reference = format!(
        "+refs/heads/{}:refs/remotes/{selected}/{}",
        prepared.target, prepared.target
    );
    let cached = repository
        .directory
        .parent()
        .is_some_and(|dir| dir.join(".ssikssik-git-download/ready").is_file())
        && heads.get(&prepared.target).is_some_and(|sha| {
            transfer(
                &[
                    "bash",
                    "scripts/ssikssik_git_download.sh",
                    "import",
                    sha,
                    selected,
                    &format!("refs/heads/{}", prepared.target),
                ],
                60,
            )
            .is_ok()
        });
    let output = if cached {
        "Using previously downloaded Git objects.".into()
    } else {
        let mut args = vec!["git", "fetch", "--no-tags", "--no-recurse-submodules"];
        // A shallow checkout may otherwise download the merged branch's entire
        // model history. Match the filter used by the download cache.
        if options.allow_onroad
            && repository.directory.join(".git/shallow").is_file()
            && crate::git_status::is_prebuilt_runtime_repo(repository.directory)
        {
            let url = git(
                repository,
                &["remote", "get-url", selected],
                Options::default(),
            )?;
            if url.starts_with("https://github.com/") || url.starts_with("file:///") {
                // Before the first merge even small files can carry thousands
                // of old revisions. Once warm, take small deltas in one trip.
                let merge = git(
                    repository,
                    &["rev-list", "--first-parent", "--merges", "-1", "HEAD", "--"],
                    Options::default(),
                )?;
                args.push(if merge.trim().is_empty() {
                    "--filter=blob:none"
                } else {
                    "--filter=blob:limit=256k"
                });
            }
        }
        args.extend(["--", selected, &reference]);
        transfer(&args, crate::tools::download::GIT_DOWNLOAD_SECONDS)?
    };
    if !output.is_empty() {
        messages.push(output);
    }
    messages.push(upstream::finish(repository, &selection, &prepared)?);
    messages.push("Git configuration verified.".into());
    Ok(None)
}
