import asyncio
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import types

import pytest

from openpilot.selfdrive.ssikssik.server.services import git_config, git_state, git_status, git_transfer
from openpilot.selfdrive.ssikssik.server.services.git_config import (
  fetch_all_commands, fetch_branch_commands, prepare_git_pull, repair_git_config, list_remote_refs,
)


def git(repo, *args, check=True):
  proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, encoding="utf-8", errors="replace")
  if check:
    assert proc.returncode == 0, proc.stdout + proc.stderr
  return proc.stdout.strip() if check else proc


@pytest.fixture(autouse=True)
def isolated_git(monkeypatch, tmp_path):
  monkeypatch.setattr(git_transfer, "PARAMS_DIR", tmp_path)
  (tmp_path / "IsOffroad").write_bytes(b"1")
  (tmp_path / "IsOnroad").write_bytes(b"0")
  git_status.clear_git_status_cache()
  monkeypatch.setenv("GIT_CONFIG_GLOBAL", os.devnull)
  monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
  monkeypatch.setenv("GIT_TERMINAL_PROMPT", "0")


def checkout(tmp_path, branch="carrot-wip"):
  seed, remote, device = (tmp_path / name for name in ("seed", "origin.git", "device"))
  seed.mkdir()
  git(seed, "init", "-b", branch)
  git(seed, "config", "user.name", "Git repair test")
  git(seed, "config", "user.email", "test@example.invalid")
  (seed / "version.txt").write_text("old\n")
  git(seed, "add", "version.txt")
  git(seed, "commit", "-qm", "initial")
  git(tmp_path, "clone", "--bare", str(seed), str(remote))
  git(tmp_path, "clone", "--depth=1", "--branch", branch, remote.as_uri(), str(device))
  (seed / "version.txt").write_text("new\n")
  git(seed, "commit", "-qam", "update")
  git(seed, "push", str(remote), branch)
  return seed, remote, device


def test_history_commit_uses_only_the_displayed_revision_and_preserves_body(tmp_path, monkeypatch):
  seed, _, _ = checkout(tmp_path, "main")
  git(seed, "commit", "--allow-empty", "-qm", "Improve <history>", "-m", "First line\n\n둘째 줄\t유지")
  monkeypatch.setattr(git_status, "REPO_DIR", str(seed))
  short = git(seed, "rev-parse", "--short", "HEAD")
  assert asyncio.run(git_status.history_commit(short)) == {
    "hash": short, "date": git(seed, "log", "-1", "--format=%cs"), "subject": "Improve <history>", "body": "First line\n\n둘째 줄\t유지",
  }
  previous = git(seed, "rev-parse", "--short", "HEAD~1")
  assert asyncio.run(git_status.history_commit(previous))["body"] == ""
  assert asyncio.run(git_status.history_commit("HEAD")) is None
  assert asyncio.run(git_status.history_commit("--all")) is None
  assert git(seed, "rev-parse", "--short", "HEAD") == short


def test_pending_commits_preview_only_reads_incoming_history(tmp_path, monkeypatch):
  seed, remote, device = checkout(tmp_path, "main")
  git(seed, "commit", "--allow-empty", "-qm", "웹 설정 <변경>", "-m", "첫 줄\n\n다음 줄\t상세")
  git(seed, "push", str(remote), "main")
  git(device, "fetch", "origin")
  git(device, "-c", "user.name=Test", "-c", "user.email=test@example.invalid", "commit", "--allow-empty", "-qm", "local only")
  before = git(device, "rev-parse", "HEAD")
  status = {"state": "ok", "behind": 2, "head": before, "target_head": git(device, "rev-parse", "origin/main")}
  monkeypatch.setattr(git_status, "REPO_DIR", str(device))

  commits = asyncio.run(git_status.pending_commits(status))
  assert [item["subject"] for item in commits] == ["웹 설정 <변경>", "update"]
  assert commits[0]["body"] == "첫 줄\n\n다음 줄\t상세"
  assert status["target_head"].startswith(commits[0]["hash"])
  assert commits[1]["body"] == ""
  assert asyncio.run(git_status.pending_commits(status, 1)) == commits[1:]
  assert asyncio.run(git_status.pending_commits(status, 2)) == []
  assert asyncio.run(git_status.pending_commits({"state": "busy"})) == []
  assert git(device, "rev-parse", "HEAD") == before
  assert (device / "version.txt").read_text() == "old\n"


@pytest.mark.parametrize("branch", ["carrot-wip", "carrot-cinque-terre", "carrot-bmr_v6"])
def test_migrated_fetch_and_upstream_repaired_without_switching_model(tmp_path, branch):
  _, remote, device = checkout(tmp_path, branch)
  old_spec = "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging"
  git(device, "config", "--replace-all", "remote.origin.fetch", old_spec)
  git(device, "config", f"branch.{branch}.merge", "refs/heads/release-tizi-staging")
  before = git(device, "rev-parse", "HEAD")
  failed = git(device, "pull", "--ff-only", check=False)
  assert failed.returncode != 0
  assert "couldn't find remote ref refs/heads/release-tizi-staging" in failed.stderr

  rc, output = repair_git_config(str(device))

  assert rc == 0, output
  assert "Removed obsolete fetch ref" in output
  assert f"Upstream repaired: {branch} -> origin/{branch}" in output
  assert git(device, "branch", "--show-current") == branch
  assert git(device, "rev-parse", "HEAD") == before
  assert git(device, "remote", "get-url", "origin") == remote.as_uri()
  git(device, "pull", "--ff-only")
  assert git(device, "rev-parse", "HEAD") == git(remote, "rev-parse", f"refs/heads/{branch}")


def test_removes_duplicate_stale_refs_but_preserves_custom_mappings_and_changes(tmp_path):
  _, _, device = checkout(tmp_path)
  old_spec = "+refs/heads/deleted:refs/remotes/origin/deleted"
  for spec in [old_spec, old_spec, "+refs/tags/*:refs/tags/*", "^refs/heads/private/*"]:
    git(device, "config", "--add", "remote.origin.fetch", spec)
  (device / "version.txt").write_text("local staged change\n")
  git(device, "add", "version.txt")
  (device / "untracked.txt").write_text("keep me\n")
  status = git(device, "status", "--porcelain")
  index = git(device, "write-tree")
  head = git(device, "rev-parse", "HEAD")

  rc, output = repair_git_config(str(device))

  assert rc == 0, output
  specs = git(device, "config", "--get-all", "remote.origin.fetch").splitlines()
  assert old_spec not in specs
  assert "+refs/tags/*:refs/tags/*" in specs
  assert "^refs/heads/private/*" in specs
  assert git(device, "status", "--porcelain") == status
  assert git(device, "write-tree") == index
  assert git(device, "rev-parse", "HEAD") == head


def test_valid_differently_named_upstream_and_non_origin_remote_are_preserved(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "remote", "rename", "origin", "my-fork")
  git(device, "branch", "-m", "my-local-branch")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "my-fork/carrot-wip"
  assert git(device, "branch", "--show-current") == "my-local-branch"
  before = (device / ".git/config").read_bytes()
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert (device / ".git/config").read_bytes() == before


def test_missing_upstream_reconnected_by_exact_current_branch_name(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "--unset-upstream")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "origin/carrot-wip"


def test_missing_remote_branch_does_not_guess_a_model_or_modify_config(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "carrot-missing-model")
  git(device, "config", "branch.carrot-missing-model.merge", "refs/heads/deleted")
  before = (device / ".git/config").read_bytes()
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "No valid upstream or matching remote branch" in output
  assert (device / ".git/config").read_bytes() == before
  assert git(device, "branch", "--show-current") == "carrot-missing-model"


def test_unreachable_remote_preserves_config_and_worktree(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "remote", "set-url", "origin", str(tmp_path / "missing.git"))
  before = (device / ".git/config").read_bytes()
  (device / "version.txt").write_text("keep local change\n")
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "Git configuration repair failed" in output
  assert (device / ".git/config").read_bytes() == before
  assert (device / "version.txt").read_text() == "keep local change\n"


def test_remote_change_can_repair_fetch_before_user_selects_a_new_branch(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "release-tizi-staging")
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  rc, output = repair_git_config(str(device), remote="origin", repair_upstream=False)
  assert rc == 0, output
  assert git(device, "branch", "--show-current") == "release-tizi-staging"
  git(device, "fetch", "origin")
  assert git(device, "rev-parse", "--verify", "refs/remotes/origin/carrot-wip")


def test_detached_head_remains_detached(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "checkout", "--detach")
  head = git(device, "rev-parse", "HEAD")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "branch", "--show-current") == ""
  assert git(device, "rev-parse", "HEAD") == head


def test_fetch_failure_does_not_reconnect_upstream(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  git(device, "config", "branch.carrot-wip.merge", "refs/heads/deleted")
  original = git_config.run_transfer

  def fail_fetch(repo, argv, timeout):
    if argv[:2] == ["git", "fetch"]:
      return 1, "fetch failed"
    return original(repo, argv, timeout)

  monkeypatch.setattr(git_config, "run_transfer", fail_fetch)
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "fetch failed" in output
  assert git(device, "config", "branch.carrot-wip.merge") == "refs/heads/deleted"


@pytest.fixture
def web_dispatcher(tmp_path, monkeypatch):
  """Load the real tool dispatcher without starting vehicle-only feature imports."""
  from openpilot.common import repo_update
  monkeypatch.setattr(repo_update, "LOCK_PATH", str(tmp_path / "repo.lock"))
  _, _, device = checkout(tmp_path)
  server_dir = Path(__file__).parents[1]
  base = "openpilot.selfdrive.ssikssik.server.features"
  for name, directory in [(base, server_dir / "features"), (base + ".tools", server_dir / "features/tools")]:
    package = types.ModuleType(name)
    package.__path__ = [str(directory)]
    monkeypatch.setitem(sys.modules, name, package)
  hardware = types.ModuleType("openpilot.system.hardware")
  hardware.HARDWARE = types.SimpleNamespace(get_device_type=lambda: "tici")
  monkeypatch.setitem(sys.modules, hardware.__name__, hardware)
  loaded = {}
  for name in ("jobs", "actions", "dispatcher"):
    module_name = f"{base}.tools.{name}"
    spec = importlib.util.spec_from_file_location(module_name, server_dir / f"features/tools/{name}.py")
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, module_name, module)
    spec.loader.exec_module(module)
    loaded[name] = module
  dispatcher = loaded["dispatcher"]
  monkeypatch.setattr(dispatcher.jobs, "persist_changed", lambda: None)
  monkeypatch.setattr(git_state, "SSIKSSIK_STATE_DIR", str(tmp_path))
  monkeypatch.setattr(git_state, "SSIKSSIK_GIT_STATE_PATH", str(tmp_path / "git.json"))
  monkeypatch.setattr(git_state, "BOOT_ID_PATH", tmp_path / "boot_id")
  git_state.BOOT_ID_PATH.write_text("first-boot\n")
  monkeypatch.setattr(dispatcher, "clear_recovered_git_ref_error", lambda: None)
  real_run = subprocess.run
  commands = []

  def run(argv, **kwargs):
    if kwargs.get("cwd") == "/data/openpilot":
      kwargs["cwd"] = str(device)
      commands.append(argv)
    return real_run(argv, **kwargs)

  async def capture(argv, *, cwd, **kwargs):
    result = run(argv, cwd=cwd, timeout=kwargs["timeout"], capture_output=True, text=True)
    return result.returncode, result.stdout + result.stderr

  async def stream(job, argv, *, cwd, **kwargs):
    rc, out = await capture(argv, cwd=cwd, **kwargs)
    dispatcher.jobs.append(job, out)
    return rc

  real_popen = subprocess.Popen

  def popen(argv, **kwargs):
    if kwargs.get("cwd") == "/data/openpilot":
      kwargs["cwd"] = str(device)
      # Record the actual Git operation inside the supervised download wrapper.
      commands.append(["git", *argv[4:]] if argv[0] == "bash" and argv[2:3] == ["transfer"] else argv)
    return real_popen(argv, **kwargs)

  monkeypatch.setattr(subprocess, "Popen", popen)
  monkeypatch.setattr(subprocess, "run", run)
  monkeypatch.setattr(dispatcher.jobs, "capture_exec", capture)
  monkeypatch.setattr(dispatcher.jobs, "stream_exec", stream)
  return dispatcher, device, commands


@pytest.mark.parametrize('api', ['job', 'sync'])
@pytest.mark.parametrize('action', ['reboot', 'reset_calib', 'rebuild_all'])
def test_web_reboots_use_chime_helper(web_dispatcher, monkeypatch, api, action):
  dispatcher, _, _ = web_dispatcher
  calls = []
  real_popen = subprocess.Popen

  def popen(argv, **kwargs):
    if argv[0] == 'bash':
      calls.append(('command', argv))
      return None
    return real_popen(argv, **kwargs)

  monkeypatch.setattr(dispatcher, 'spawn_reboot', lambda **kw: calls.append(('reboot', kw)))
  monkeypatch.setattr(dispatcher, 'request_full_rebuild', lambda: calls.append(('request', None)))
  monkeypatch.setattr(dispatcher.subprocess, 'Popen', popen)
  monkeypatch.setattr(dispatcher.os, 'remove', lambda path: None)

  async def no_sleep(delay):
    pass

  monkeypatch.setattr(dispatcher.asyncio, 'sleep', no_sleep)
  result = dispatch(dispatcher, api, action)
  assert result['ok']
  delay = {'delay': 1.0} if action in ('reset_calib', 'rebuild_all') and api == 'sync' else {}
  # Rebuild All never runs SCons from the web server; it leaves a request for
  # the launcher and reboots.
  assert calls == ([('request', None)] if action == 'rebuild_all' else []) + [('reboot', delay)]


@pytest.mark.parametrize('api', ['job', 'sync'])
def test_rebuild_all_does_not_reboot_without_request(web_dispatcher, monkeypatch, api):
  dispatcher, _, _ = web_dispatcher
  calls = []

  def fail():
    raise OSError('read-only file system')

  monkeypatch.setattr(dispatcher, 'spawn_reboot', lambda **kw: calls.append(('reboot', kw)))
  monkeypatch.setattr(dispatcher, 'request_full_rebuild', fail)
  result = dispatch(dispatcher, api, 'rebuild_all')
  assert not result['ok'] and 'read-only file system' in result['error']
  assert calls == []


def dispatch(dispatcher, api, action, **payload):
  if api == "job":
    job = {"id": "git-repair-test", "action": action, "payload": payload}
    asyncio.run(dispatcher.run_tool_job(job))
    return job["result"]
  response = asyncio.run(dispatcher.dispatch_sync(None, {"action": action, **payload}))
  return json.loads(response.text)


@pytest.mark.parametrize("api", ["job", "sync"])
def test_manual_pull_recovers_orphaned_index_lock(web_dispatcher, api, monkeypatch):
  from openpilot.common import repo_update
  dispatcher, device, _ = web_dispatcher
  lock = device / ".git/index.lock"
  lock.write_bytes(b"interrupted Git operation")
  monkeypatch.setattr(repo_update, "STALE_INDEX_SECONDS", -1)
  monkeypatch.setattr(repo_update, "git_process_running", lambda: False)
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert not lock.exists()


@pytest.mark.parametrize("api", ["job", "sync"])
def test_manual_git_waits_while_build_owns_checkout(web_dispatcher, api):
  from openpilot.common.repo_update import repo_lock
  dispatcher, _, commands = web_dispatcher
  with repo_lock():
    result = dispatch(dispatcher, api, "git_pull")
  assert not result["ok"]
  assert result["error_code"] == "GIT_BUSY"
  assert commands == []


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("mode", ["hard", "mixed", "soft"])
def test_web_reset_repairs_migration_before_requested_reset(web_dispatcher, api, mode):
  dispatcher, device, commands = web_dispatcher
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  git(device, "config", "branch.carrot-wip.merge", "refs/heads/release-tizi-staging")
  (device / "version.txt").write_text("user change\n")

  result = dispatch(dispatcher, api, "git_reset", mode=mode, target="origin/carrot-wip")

  assert result["ok"], result
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "origin/carrot-wip"
  fetch = ["git", "fetch", "--prune", "--no-recurse-submodules", "origin", "+refs/heads/carrot-wip:refs/remotes/origin/carrot-wip"]
  assert commands.index(fetch) < commands.index(["git", "reset", f"--{mode}", "origin/carrot-wip"])
  assert (device / "version.txt").read_text() == ("new\n" if mode == "hard" else "user change\n")


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("mode", ["hard", "mixed", "soft"])
def test_web_reset_head_only_uses_local_checkout(web_dispatcher, api, mode):
  dispatcher, device, commands = web_dispatcher
  git(device, "remote", "set-url", "origin", str(device / "offline.git"))
  before = git(device, "show-ref")
  (device / "version.txt").write_text("user change\n")
  result = dispatch(dispatcher, api, "git_reset", mode=mode, target="HEAD")
  assert result["ok"], result
  assert not any(cmd[:2] in (["git", "fetch"], ["git", "ls-remote"]) for cmd in commands)
  assert git(device, "show-ref") == before
  assert (device / "version.txt").read_text() == ("old\n" if mode == "hard" else "user change\n")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_pull_reboot_notice_follows_device_boot_even_when_remote_is_offline(web_dispatcher, api, monkeypatch):
  from openpilot.selfdrive.ssikssik.server.features.tools import routes
  dispatcher, _, _ = web_dispatcher

  async def offline(**kwargs):
    return {"state": "fetch_error"}

  monkeypatch.setattr(routes, "get_git_status", offline)

  def pending():
    response = asyncio.run(routes.api_tools_git_status(types.SimpleNamespace(query={})))
    return json.loads(response.body)["reboot_pending"]

  assert git_state.write_git_state({"git_pull_ok": True, "git_pull_time": 123})
  assert not pending()
  assert dispatch(dispatcher, api, "git_pull")["ok"]
  assert pending()
  assert dispatch(dispatcher, api, "git_pull")["ok"]
  assert pending()
  git_state.BOOT_ID_PATH.write_text("second-boot\n")
  assert not pending()
  assert dispatch(dispatcher, api, "git_pull")["ok"]
  assert not pending()
  git_state.BOOT_ID_PATH.unlink()
  assert not pending()


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_pull_repairs_config_and_updates_current_branch(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert (device / "version.txt").read_text() == "new\n"
  assert git(device, "branch", "--show-current") == "carrot-wip"


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("action", ["git_reset", "git_pull"])
def test_web_repair_failure_does_not_reset_or_pull(web_dispatcher, api, action):
  dispatcher, device, commands = web_dispatcher
  git(device, "remote", "set-url", "origin", str(device / "missing.git"))
  (device / "version.txt").write_text("keep my changes\n")
  result = dispatch(dispatcher, api, action, mode="hard", target="origin/carrot-wip")
  assert not result["ok"], result
  assert not any(cmd[:2] in (["git", "reset"], ["git", "pull"]) for cmd in commands)
  assert (device / "version.txt").read_text() == "keep my changes\n"


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("action", ["git_remote_set", "git_remote_add"])
def test_web_remote_change_removes_inherited_fetch_ref(web_dispatcher, api, action):
  dispatcher, device, _ = web_dispatcher
  url = git(device, "remote", "get-url", "origin")
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  result = dispatch(dispatcher, api, action, name="origin", url=url)
  assert result["ok"], result
  git(device, "fetch", "origin")


def add_other_model(device):
  seed = device.parent / "seed"
  remote = device.parent / "origin.git"
  git(seed, "checkout", "-b", "carrot-other", "HEAD~1")
  (seed / "other-model.txt").write_text("other model only\n")
  git(seed, "add", "other-model.txt")
  git(seed, "commit", "-qm", "other model")
  git(seed, "push", str(remote), "carrot-other")
  git(device, "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*")
  return git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("duplicate_tracking", [False, True])
def test_pull_applies_only_selected_model_despite_multiple_fetch_heads(web_dispatcher, monkeypatch, api, duplicate_tracking):
  dispatcher, device, commands = web_dispatcher
  expected = add_other_model(device)
  if duplicate_tracking:
    git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
    failed = git(device, "pull", "--ff-only", check=False)
    assert failed.returncode != 0
    assert "Cannot fast-forward to multiple branches" in failed.stderr

  def prepare(repo):
    result = prepare_git_pull(repo)
    # Reproduce an unrelated fetch changing FETCH_HEAD after target selection.
    git(device, "fetch", "origin", "carrot-wip", "carrot-other")
    assert len((device / ".git/FETCH_HEAD").read_text().splitlines()) == 2
    return result

  monkeypatch.setattr(dispatcher, "prepare_git_pull", prepare)
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == expected
  assert git(device, "branch", "--show-current") == "carrot-wip"
  assert git(device, "config", "--get-all", "branch.carrot-wip.merge") == "refs/heads/carrot-wip"
  assert not (device / "other-model.txt").exists()
  assert ["git", "merge", "--ff-only", expected] in commands


def test_ambiguous_tracking_without_exact_branch_does_not_guess_model(tmp_path):
  _, _, device = checkout(tmp_path)
  add_other_model(device)
  git(device, "branch", "-m", "unknown-model")
  git(device, "config", "--add", "branch.unknown-model.merge", "refs/heads/carrot-other")
  config = (device / ".git/config").read_bytes()
  before = git(device, "rev-parse", "HEAD")
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert (device / ".git/config").read_bytes() == config
  assert git(device, "rev-parse", "HEAD") == before


def test_status_uses_live_branch_without_fetch_or_ref_changes(web_dispatcher, monkeypatch):
  _, device, _ = web_dispatcher
  expected = add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  monkeypatch.setattr(git_status, "REPO_DIR", str(device))
  before = git(device, "show-ref")
  for force in (False, True):
    status = asyncio.run(git_status.get_git_status(force=force))
    assert status["state"] == "ok" and status["available"], status
    assert status["target_head"] == expected and status["head"] != expected
    assert not status["counts_known"] and status["behind"] == status["ahead"] == 0
    assert asyncio.run(git_status.pending_commits(status)) == []
    assert git(device, "show-ref") == before
    assert not (device / ".git/FETCH_HEAD").exists()
    assert git(device, "cat-file", "-e", expected, check=False).returncode != 0

  git(device, "fetch", "origin", "carrot-wip")
  status = asyncio.run(git_status.get_git_status(force=True))
  assert status["counts_known"] and status["behind"] == 1
  assert len(asyncio.run(git_status.pending_commits(status))) == 1
  assert git(device, "rev-parse", "HEAD") != expected


def test_recovery_pull_uses_same_selected_branch_repair(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  expected = add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  monkeypatch.chdir(device)
  assert git_config.main() == 0
  assert git(device, "rev-parse", "HEAD") == expected
  assert not (device / "other-model.txt").exists()


def test_duplicate_tracking_preserves_valid_renamed_branch_and_remote(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "my-local-branch")
  git(device, "remote", "rename", "origin", "my-fork")
  git(device, "config", "--add", "branch.my-local-branch.merge", "refs/heads/carrot-wip")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  assert target == git(device, "rev-parse", "refs/remotes/my-fork/carrot-wip")
  assert git(device, "config", "--get-all", "branch.my-local-branch.merge") == "refs/heads/carrot-wip"
  assert git(device, "branch", "--show-current") == "my-local-branch"


def test_duplicate_tracking_is_not_repaired_before_successful_fetch(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  before = (device / ".git/config").read_bytes()
  original = git_config.run_transfer

  def fail_fetch(repo, argv, timeout):
    if argv[:2] == ["git", "fetch"]:
      return 1, "fetch failed"
    return original(repo, argv, timeout)

  monkeypatch.setattr(git_config, "run_transfer", fail_fetch)
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert (device / ".git/config").read_bytes() == before


@pytest.mark.parametrize("api", ["job", "sync"])
def test_pull_refuses_divergence_without_merging_other_history(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  git(device, "config", "user.name", "Local change")
  git(device, "config", "user.email", "test@example.invalid")
  (device / "local.txt").write_text("local commit\n")
  git(device, "add", "local.txt")
  git(device, "commit", "-qm", "local commit")
  before = git(device, "rev-parse", "HEAD")
  result = dispatch(dispatcher, api, "git_pull")
  assert not result["ok"], result
  assert git(device, "rev-parse", "HEAD") == before


FETCH_ALL = ["git", "fetch", "--all", "--prune"]


def shallow_layout(device):
  """Depth-1 device on carrot-wip; upstream then adds a merge, a long side line and branches on/ahead of the new tip."""
  seed, remote = device.parent / "seed", device.parent / "origin.git"
  git(device, "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*")

  def commit(name):
    (seed / f"{name}.txt").write_text(f"{name}\n")
    git(seed, "add", f"{name}.txt")
    git(seed, "commit", "-qm", name)

  git(seed, "checkout", "-q", "-b", "long-line", "HEAD~1")
  for i in range(30):
    commit(f"long{i}")
  git(seed, "checkout", "-q", "-b", "feature", "carrot-wip")
  commit("feature")
  git(seed, "checkout", "-q", "carrot-wip")
  git(seed, "merge", "-q", "--no-ff", "-m", "merge feature", "feature")
  # Fetched with --depth=1 these two would be marked shallow and cut HEAD off the tracked tip.
  git(seed, "branch", "same-as-tip")
  git(seed, "branch", "mid", "HEAD~1")
  git(seed, "checkout", "-q", "-b", "ahead")
  commit("ahead")
  git(seed, "checkout", "-q", "carrot-wip")
  git(seed, "push", "-q", str(remote), "--all")
  fork = device.parent / "fork.git"
  git(device.parent, "clone", "-q", "--bare", str(remote), str(fork))
  git(device, "remote", "add", "fork", fork.as_uri())
  return seed, {"origin": remote, "fork": fork}, device


def run_steps(device, steps):
  for argv in steps:
    proc = subprocess.run(argv, cwd=device, capture_output=True, text=True, timeout=60)
    assert proc.returncode == 0, (argv, proc.stdout + proc.stderr)


def has_ref(device, ref):
  return git(device, "rev-parse", "--verify", "--quiet", ref, check=False).returncode == 0


def missing_objects(device, seed, *branches):
  shas = "".join(git(seed, "rev-parse", branch) + "\n" for branch in branches)
  proc = subprocess.run(["git", "cat-file", "--batch-check"], cwd=device, input=shas, capture_output=True, text=True)
  return all(line.endswith(" missing") for line in proc.stdout.splitlines())


def push_commit(seed, remote, name):
  (seed / f"{name}.txt").write_text(f"{name}\n")
  git(seed, "add", f"{name}.txt")
  git(seed, "commit", "-qm", name)
  git(seed, "push", "-q", str(remote), "carrot-wip")


FOREIGN = ("long-line", "feature", "same-as-tip", "mid", "ahead")


def test_fetch_all_commands_keep_full_clone_command(tmp_path):
  _, remote, _ = checkout(tmp_path)
  full = tmp_path / "full"
  git(tmp_path, "clone", "-q", remote.as_uri(), str(full))
  for command in (FETCH_ALL, ["git", "fetch", "origin", "--prune", "--force"]):
    assert list(fetch_all_commands(str(full), command)) == [command]
  assert list(fetch_branch_commands(str(full), "origin", "never-fetched")) == []
  assert list_remote_refs(str(full)) == (0, "origin/carrot-wip")


@pytest.mark.parametrize("upstream", ["origin", "fork", "detached"])
def test_fetch_all_commands_shallow_clone_fetches_only_tracked_upstreams(tmp_path, upstream):
  # 12-08 device: even depth-1 tips of the old foreign branches were 210 MB and timed out; none may be downloaded.
  _, _, device = checkout(tmp_path)
  seed, remotes, _ = shallow_layout(device)
  head = git(device, "rev-parse", "HEAD")
  for name in remotes:
    git(device, "update-ref", f"refs/remotes/{name}/gone", head)
  if upstream == "detached":
    git(device, "checkout", "-q", "--detach")
  else:
    git(device, "config", "branch.carrot-wip.remote", upstream)

  run_steps(device, fetch_all_commands(str(device), FETCH_ALL))

  for name in remotes:
    assert not has_ref(device, f"refs/remotes/{name}/gone")
    assert not any(has_ref(device, f"refs/remotes/{name}/{foreign}") for foreign in FOREIGN)
  assert missing_objects(device, seed, "long-line", "ahead")
  tracked = "origin" if upstream == "detached" else upstream
  assert git(device, "rev-parse", f"refs/remotes/{tracked}/carrot-wip") == git(seed, "rev-parse", "carrot-wip")
  if upstream == "detached":
    assert git(device, "rev-parse", "HEAD") == head
    return
  git(device, "merge", "-q", "--ff-only", "@{upstream}")
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")
  push_commit(seed, remotes[upstream], "next")
  git(device, "pull", "-q", "--ff-only")
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_branch_list_on_shallow_clone_lists_ls_remote_without_download(web_dispatcher, api):
  dispatcher, device, commands = web_dispatcher
  seed, remotes, _ = shallow_layout(device)
  result = dispatch(dispatcher, api, "git_branch_list")
  assert result["ok"], result
  assert not any(cmd[:2] == ["git", "fetch"] for cmd in commands)
  advertised = {f"{name}/{line.split(chr(9))[1].removeprefix('refs/heads/')}"
                for name in remotes for line in git(device, "ls-remote", "--heads", name).splitlines()}
  assert len(advertised) == 12
  assert set(result["branches"]) == advertised | {"carrot-wip"}
  assert not has_ref(device, "refs/remotes/origin/long-line") and not has_ref(device, "refs/remotes/fork/ahead")
  assert missing_objects(device, seed, "long-line", "ahead")
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("branch", ["ahead", "same-as-tip"])
def test_web_checkout_never_fetched_branch_on_shallow_clone(web_dispatcher, api, branch):
  dispatcher, device, _ = web_dispatcher
  seed, remotes, _ = shallow_layout(device)
  result = dispatch(dispatcher, api, "git_checkout", branch=f"origin/{branch}", kind="remote", remote="origin", name=branch)
  assert result["ok"], result
  assert git(device, "branch", "--show-current") == branch
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", branch)
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == f"origin/{branch}"
  assert missing_objects(device, seed, "long-line")
  shallow = (device / ".git/shallow").read_text()
  if branch == "ahead":
    assert git(device, "rev-list", "--count", "HEAD") == "1"
  else:
    # Its commit was already complete (tracked tip): a depth-1 fetch would have cut carrot-wip's pull below.
    assert git(device, "rev-parse", "HEAD") not in shallow

  push_commit(seed, remotes["origin"], "while-away")
  result = dispatch(dispatcher, api, "git_checkout", branch="carrot-wip", kind="local", name="carrot-wip")
  assert result["ok"], result
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_repo_preview_leaves_tracking_untouched_until_manual_pull(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  seed, remotes, _ = shallow_layout(device)
  git(device, "config", f"url.{remotes['origin'].as_uri()}.insteadOf", "https://github.com/ajouatom/openpilot.git")
  git(device, "update-ref", "-d", "refs/remotes/origin/carrot-wip")
  git(device, "update-ref", "refs/remotes/origin/gone", "HEAD")
  result = dispatch(dispatcher, api, "git_reset_repo_fetch")
  assert result["ok"], result
  assert not has_ref(device, "refs/remotes/origin/carrot-wip")
  assert has_ref(device, "refs/remotes/origin/gone") and not has_ref(device, "refs/remotes/origin/long-line")
  assert missing_objects(device, seed, "long-line", "ahead")
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")


def test_fetch_all_commands_switch_away_and_back_keeps_pull_working(tmp_path):
  # Review 12-08: on X, a fetch-all took origin/carrot-wip at depth 1 and the left-behind carrot-wip could no longer ff.
  seed, remote, device = checkout(tmp_path)
  git(device, "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*")
  git(seed, "checkout", "-q", "-b", "X")
  (seed / "x.txt").write_text("x\n")
  git(seed, "add", "x.txt")
  git(seed, "commit", "-qm", "x")
  git(seed, "push", "-q", str(remote), "X")
  git(seed, "checkout", "-q", "carrot-wip")

  run_steps(device, fetch_all_commands(str(device), FETCH_ALL))
  assert not has_ref(device, "refs/remotes/origin/X")
  git(device, "merge", "-q", "--ff-only", "origin/carrot-wip")
  run_steps(device, fetch_branch_commands(str(device), "origin", "X"))
  git(device, "switch", "-q", "-c", "X", "--track", "origin/X")
  (seed / "version.txt").write_text("newer\n")
  git(seed, "commit", "-qam", "upstream moves while the device is on X")
  git(seed, "push", "-q", str(remote), "carrot-wip")
  run_steps(device, fetch_all_commands(str(device), FETCH_ALL))
  git(device, "switch", "-q", "carrot-wip")
  git(device, "merge", "-q", "--ff-only", "origin/carrot-wip")
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_repo_reset_on_shallow_clone_lists_server_branches_and_uses_current_tips(web_dispatcher, api):
  # Review 12-08: the reset list came from `git branch -r` (only fetched refs) and a stale foreign ref reset to an old commit.
  dispatcher, device, _ = web_dispatcher
  seed, remotes, _ = shallow_layout(device)
  git(device, "config", f"url.{remotes['origin'].as_uri()}.insteadOf", "https://github.com/ajouatom/openpilot.git")
  result = dispatch(dispatcher, api, "git_reset_repo_fetch")
  assert result["ok"], result
  server = {line.split("\t")[1].removeprefix("refs/heads/") for line in git(device, "ls-remote", "--heads", "origin").splitlines()}
  assert set(result["branches"]) == server
  git(device, "update-ref", "refs/remotes/origin/mid", git(device, "rev-parse", "HEAD"))  # left over, older than the server's mid
  for branch in ("ahead", "mid"):
    result = dispatch(dispatcher, api, "git_reset_repo_checkout", branch=branch)
    assert result["ok"], result
    assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", branch)


@pytest.mark.parametrize("api", ["job", "sync"])
def test_full_clone_listing_reads_live_refs_without_updating_local_data(web_dispatcher, api):
  dispatcher, device, commands = web_dispatcher
  git(device, "fetch", "--unshallow", "origin")
  seed = device.parent / "seed"
  remote = device.parent / "origin.git"
  push_commit(seed, remote, "new-remote-only")
  git(seed, "push", str(remote), "HEAD:refs/heads/remote-only")
  before = git(device, "show-ref")
  result = dispatch(dispatcher, api, "git_branch_list")
  assert result["ok"] and "origin/remote-only" in result["branches"], result
  assert git(device, "show-ref") == before
  assert not any(argv[:2] == ["git", "fetch"] for argv in commands)
  assert missing_objects(device, seed, "HEAD")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_non_offroad_blocks_status_and_manual_git_before_any_commands(web_dispatcher, tmp_path, api):
  dispatcher, _, commands = web_dispatcher
  for off, on in [(b"1", b"1"), (b"1", b""), (b"", b"0"), (b"1", b"bad")]:
    (tmp_path / "IsOffroad").write_bytes(off)
    (tmp_path / "IsOnroad").write_bytes(on)
    status = asyncio.run(git_status.get_git_status(force=True))
    assert status["state"] == "onroad" and not status["download_only"]
    for action in ("git_branch_list", "git_reset_repo_fetch", "git_pull", "git_sync", "git_checkout"):
      assert not dispatch(dispatcher, api, action)["ok"]
  assert not commands
  (tmp_path / "IsOffroad").write_bytes(b"0")
  (tmp_path / "IsOnroad").write_bytes(b"1")
  for action in ("git_branch_list", "git_reset_repo_fetch", "git_sync", "git_checkout"):
    assert not dispatch(dispatcher, api, action)["ok"]
  assert not commands


@pytest.mark.parametrize("api", ["job", "sync"])
def test_onroad_manual_git_pull_and_reboot_allowed_while_unknown_blocked(web_dispatcher, tmp_path, monkeypatch, api):
  dispatcher, device, reboots = onroad_checkout(web_dispatcher, tmp_path, monkeypatch)
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert (device / "version.txt").read_text() == "new\n"
  assert dispatch(dispatcher, api, "reboot", after_git_pull=True)["ok"]
  assert reboots == [True]
  (tmp_path / "IsOffroad").write_bytes(b"1")
  (tmp_path / "IsOnroad").write_bytes(b"1")
  assert not dispatch(dispatcher, api, "reboot", after_git_pull=True)["ok"]
  assert reboots == [True]


def test_preview_retry_bypasses_failure_and_shares_live_check(web_dispatcher, monkeypatch):
  from openpilot.selfdrive.ssikssik.server.features.tools import routes

  calls = []

  async def read():
    calls.append(True)
    await asyncio.sleep(0)
    if len(calls) < 3:
      return git_status._error_state("Could not resolve host", state="fetch_error")
    return {"state": "ok", "checked_at": int(git_status._now()), "behind": 0, "download_only": False}

  async def request(**query):
    return json.loads((await routes.api_tools_git_status(types.SimpleNamespace(query=query))).body)

  async def run():
    failed = await request(preview="1")
    assert failed["state"] == "fetch_error"
    assert await request(preview="1", force="1") == failed
    assert (await request(retry="1"))["state"] == "fetch_error"
    assert len(calls) == 1
    repeated = await request(preview="1", retry="1")
    assert repeated["state"] == "fetch_error" and repeated["retry_at"] > failed["retry_at"]
    assert await request(preview="1") == repeated
    assert len(calls) == 2
    a, b = await asyncio.gather(request(preview="1", retry="1"), request(preview="1", retry="1"))
    assert a == b == await request(preview="1")
    assert a["state"] == "ok" and "retry_at" not in a and a["commits"] == []
    assert len(calls) == 3

  monkeypatch.setattr(git_status, "_read_status", read)
  monkeypatch.setattr(git_status, "_lock", None)
  monkeypatch.setattr(routes, "read_auto_update_state", dict)
  asyncio.run(run())


def test_failed_status_checks_back_off_even_with_forced_refresh(monkeypatch, tmp_path):
  from openpilot.common import repo_update
  monkeypatch.setattr(repo_update, "LOCK_PATH", str(tmp_path / "repo.lock"))
  clock = 100.0
  calls = []

  async def read():
    calls.append(clock)
    if len(calls) == 7:
      return {"state": "ok", "checked_at": int(clock)}
    return git_status._error_state("network timeout", state="fetch_error")

  monkeypatch.setattr(git_status, "time", types.SimpleNamespace(monotonic=lambda: clock, time=lambda: clock))
  monkeypatch.setattr(git_status, "_read_status", read)
  for count, delay in enumerate((120, 240, 480, 960, 1800, 1800), 1):
    status = asyncio.run(git_status.get_git_status(force=True))
    assert status["counts_known"] is False
    assert status["retry_at"] == clock + delay
    clock += delay - 1
    assert asyncio.run(git_status.get_git_status(force=True)) == status
    assert len(calls) == count
    clock += 1
  assert asyncio.run(git_status.get_git_status())["state"] == "ok"
  assert asyncio.run(git_status.get_git_status(force=True))["retry_at"] == clock + 120


@pytest.mark.skipif(os.name == "nt", reason="POSIX process groups")
@pytest.mark.parametrize("exit_reason", ["timeout", "onroad", "cancel"])
def test_fetch_shutdown_reaps_transport_and_only_its_temporary_pack(tmp_path, monkeypatch, exit_reason):
  packs = tmp_path / ".git/objects/pack"
  packs.mkdir(parents=True)
  existing = packs / "tmp_pack_ab12CD"
  existing.write_bytes(b"do not touch")
  candidate = packs / "tmp_pack_ef34GH"
  fake = tmp_path / "git"
  fake.write_text("""#!/bin/sh
set -eu
echo partial > .git/objects/pack/tmp_pack_ef34GH
echo unrelated > .git/objects/pack/pack-untouched.pack
(sleep 2; echo orphaned > escaped) &
echo ready > started
wait
""")
  fake.chmod(0o755)
  monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
  monkeypatch.setattr(git_transfer, "git_process_running", lambda: False)

  async def interrupt():
    timeout = 1.0 if exit_reason == "timeout" else 10
    task = asyncio.create_task(git_transfer.transfer_thread(git_transfer.run_transfer, str(tmp_path), ["git", "fetch"], timeout))
    for _ in range(220):
      if (tmp_path / "started").exists():
        break
      await asyncio.sleep(0.01)
    assert (tmp_path / "started").exists()
    if exit_reason == "cancel":
      task.cancel()
      with pytest.raises(asyncio.CancelledError):
        await task
    else:
      if exit_reason == "onroad":
        (tmp_path / "IsOnroad").write_bytes(b"1")
      assert (await task)[0] == (124 if exit_reason == "timeout" else 125)
    await asyncio.sleep(2.1)
    assert not (tmp_path / "escaped").exists()

  asyncio.run(interrupt())
  assert not candidate.exists()
  assert existing.read_bytes() == b"do not touch"
  assert (packs / "pack-untouched.pack").is_file()


def test_failed_pack_cleanup_preserves_uncertain_files(tmp_path, monkeypatch):
  victim = tmp_path / "tmp_pack_a23b4z"
  other = tmp_path / "tmp_pack_ABC123"
  victim.write_bytes(b"keep")
  monkeypatch.setattr(git_transfer, "git_process_running", lambda: True)
  git_transfer._cleanup_failed_pack(tmp_path, set())
  assert victim.is_file()
  monkeypatch.setattr(git_transfer, "git_process_running", lambda: False)
  other.write_bytes(b"concurrent")
  git_transfer._cleanup_failed_pack(tmp_path, set())
  assert other.exists() and victim.exists()
  other.unlink()
  other.symlink_to(victim)
  git_transfer._cleanup_failed_pack(tmp_path, {victim.name})
  assert other.is_symlink() and victim.exists()


def test_periodic_status_never_materializes_a_promisor_commit(web_dispatcher, monkeypatch):
  from openpilot.selfdrive.ssikssik.server.services import web_settings

  _, device, _ = web_dispatcher
  git(device, "config", "remote.origin.promisor", "true")
  git(device, "config", "remote.origin.partialclonefilter", "blob:none")
  before = git(device, "count-objects", "-v")
  monkeypatch.setattr(web_settings, "read_web_settings", lambda: {"auto_update_git_pull": True})
  monkeypatch.setattr(git_status, "REPO_DIR", str(device))
  monkeypatch.setattr(git_status, "_outbound_address", lambda: "192.0.2.2")

  async def sample():
    loop = asyncio.create_task(git_status.git_status_loop(initial_delay=0))
    try:
      async with asyncio.timeout(10):
        while git_status._cache is None:
          await asyncio.sleep(0.01)
      return await git_status.get_git_status()
    finally:
      loop.cancel()
      with pytest.raises(asyncio.CancelledError):
        await loop

  result = asyncio.run(sample())
  assert result["state"] == "ok" and not result["counts_known"], result
  assert git(device, "count-objects", "-v") == before
  assert not (device / ".git/FETCH_HEAD").exists()


def prebuilt_source(tmp_path, *, filtering=True):
  seed, remote, device = checkout(tmp_path, "ssikssik-rust")
  if filtering:
    git(remote, "config", "uploadpack.allowFilter", "true")
    git(remote, "config", "uploadpack.allowAnySHA1InWant", "true")
  (device / "rust/bin").mkdir(parents=True)
  (device / "rust/bin/openpilot-runtime-install").touch()
  (device / "rust/runtime-manifest.json").touch()
  commits = []
  for step in ("intermediate", "applicable", "building"):
    (seed / "model.bin").write_bytes(os.urandom(270_000))
    (seed / "another.bin").write_bytes(os.urandom(270_000))
    git(seed, "add", "model.bin", "another.bin")
    git(seed, "commit", "-qm", step)
    commits.append(git(seed, "rev-parse", "HEAD"))
  git(seed, "push", str(remote), "ssikssik-rust")
  return seed, remote, device, commits


def source_command(device, *args, ok=True):
  script = Path(__file__).resolve().parents[5] / "scripts/ssikssik_git_download.sh"
  proc = subprocess.run(["bash", str(script), *args], cwd=device, capture_output=True, text=True, timeout=30)
  assert (proc.returncode == 0) == ok, proc.stdout + proc.stderr
  return (proc.stdout if ok else proc.stderr).strip()


def missing_source(repo, sha):
  return {line[1:] for line in git(repo, "rev-list", "--objects", "--missing=print", "--no-object-names", f"{sha}^{{tree}}", "--").splitlines()
          if line.startswith("?")}


def test_partial_prebuilt_cache_only_downloads_selected_files_and_imports_offline(tmp_path):
  seed, remote, device, (old, ready, tip) = prebuilt_source(tmp_path)
  base = git(device, "rev-parse", "HEAD")
  before = git(device, "count-objects", "-v")
  cache = tmp_path / ".ssikssik-git-download/objects.git"
  assert source_command(device, "get", "", "prebuilt") == f"{tip} 4"
  # No previous merge is reachable from this shallow HEAD. Even the small
  # file stays deferred until the installer selects a ready revision.
  assert missing_source(cache, ready) == {git(seed, "rev-parse", f"{ready}:{name}") for name in ("model.bin", "another.bin", "version.txt")}
  source_command(device, "status", tip, ok=False)
  assert "사전빌드" in source_command(device, "import", tip, ok=False)
  assert git(device, "rev-parse", "origin/ssikssik-rust") == base
  source_command(device, "applicable", tip, ready)
  assert source_command(device, "status", tip) == f"{ready} {tip}"
  assert not missing_source(cache, ready)
  assert len(missing_source(cache, tip)) == len(missing_source(cache, old)) == 2
  assert git(device, "count-objects", "-v") == before
  assert git(device, "config", "--get", "remote.origin.promisor", check=False).returncode == 1
  source_command(device, "import", old, ok=False)
  source_command(device, "import", ready)
  assert git(device, "rev-parse", "HEAD") == base
  assert git(device, "rev-parse", "origin/ssikssik-rust") == ready
  assert git(device, "remote", "get-url", "origin") == remote.as_uri()
  assert not missing_source(device, ready)
  assert missing_source(device, old)
  assert git(device, "ls-tree", "-rl", ready) == git(seed, "ls-tree", "-rl", ready)
  assert git(device, "rev-list", "--count", f"{base}..{ready}") == "3"
  git(device, "fsck", "--connectivity-only")
  # A manual pull requests the advertised tip first and resolves it again.
  source_command(device, "import", tip, "origin", "refs/heads/ssikssik-rust")
  assert git(device, "rev-parse", "origin/ssikssik-rust") == tip
  assert missing_source(device, tip) and not missing_source(device, ready)
  source_command(device, "materialize", tip)
  assert not missing_source(device, tip) and missing_source(device, old)


@pytest.mark.parametrize("mode", ["rust", "shared", "python", "no_native", "device_build", "other_branch"])
def test_rust_prebuilt_skips_only_python_reality_inputs(tmp_path, monkeypatch, mode):
  seed, remote, device, _ = prebuilt_source(tmp_path)
  folder = Path("openpilot/selfdrive/modeld/parallax/reality")
  (seed / folder).mkdir(parents=True)
  optional = [folder / "view.npz", folder / "programs_3b989fece30d5def.pkl.zst"]
  targets = [*optional, folder / "programs_keep.pkl.zst", Path("view.npz"), folder / "programs_3b989fece30d5deZ.pkl.zst"]
  if mode != "no_native":
    targets.append(folder / "view.bin")
  for path in targets:
    (seed / path).write_bytes(os.urandom(270_000))
  if mode == "shared":
    # One object may occur at an excluded path and an essential path.
    (seed / "view.npz").write_bytes((seed / optional[0]).read_bytes())
  if mode == "device_build":
    monkeypatch.setenv("SSIKSSIK_DEVICE_BUILD", "1")
  git(seed, "add", "-f", "--", *map(str, targets))
  git(seed, "commit", "-qm", "native runtime files")
  tip = git(seed, "rev-parse", "HEAD")
  git(seed, "push", str(remote), "ssikssik-rust")
  if mode == "other_branch":
    git(device, "branch", "-m", "development")
  if mode == "python":
    (device / "rust/runtime-manifest.json").unlink()
  source_command(device, "get", "", "prebuilt")
  source_command(device, "applicable", tip, tip)
  cache = tmp_path / ".ssikssik-git-download/objects.git"
  omitted = optional if mode == "rust" else optional[1:] if mode == "shared" else []
  expected = {git(seed, "rev-parse", f"HEAD:{path}") for path in omitted}
  assert missing_source(cache, tip) == expected
  source_command(device, "import", tip)
  source_command(device, "materialize", tip)
  assert missing_source(device, tip) == expected
  assert git(device, "ls-tree", "-r", tip) == git(seed, "ls-tree", "-r", tip)
  assert git(device, "rev-parse", "origin/ssikssik-rust") == tip


def test_prebuilt_after_first_merge_keeps_small_file_deltas_in_same_fetch(tmp_path):
  seed, remote, device, _ = prebuilt_source(tmp_path)
  git(seed, "checkout", "-qb", "main")
  git(seed, "commit", "--allow-empty", "-qm", "shared release")
  git(seed, "checkout", "-q", "ssikssik-rust")
  git(seed, "merge", "--no-ff", "-qm", "merge main", "main")
  git(seed, "push", str(remote), "ssikssik-rust")
  git(device, "fetch", "origin")
  git(device, "merge", "--ff-only", "origin/ssikssik-rust")
  (seed / "version.txt").write_text("small update\n")
  (seed / "model.bin").write_bytes(os.urandom(270_000))
  git(seed, "add", "--", "version.txt", "model.bin")
  git(seed, "commit", "-qm", "small delta after first merge")
  git(seed, "push", str(remote), "ssikssik-rust")
  tip = git(seed, "rev-parse", "HEAD")
  assert source_command(device, "get", "", "prebuilt") == f"{tip} 1"
  cache = tmp_path / ".ssikssik-git-download/objects.git"
  assert missing_source(cache, tip) == {git(seed, "rev-parse", "HEAD:model.bin")}
  source_command(device, "applicable", tip, tip)
  source_command(device, "import", tip)
  assert not missing_source(device, tip)


def test_prebuilt_batch_retry_replays_exact_object_list(tmp_path, monkeypatch):
  _, _, device, (_, ready, tip) = prebuilt_source(tmp_path)
  source_command(device, "get", "", "prebuilt")
  cache = tmp_path / ".ssikssik-git-download/objects.git"
  needed = missing_source(cache, ready)
  assert len(needed) == 3
  wrapper = tmp_path / "git"
  wrapper.write_text("""#!/bin/bash
set -eu
if [[ " $* " == *" fetch --progress --stdin "* ]]; then
  if [[ ! -f "$RETRY_LIST" ]]; then
    cat > "$RETRY_LIST"
    echo 'fatal: early EOF' >&2
    exit 1
  fi
  cat > "$RETRY_LIST.again"
  exec "$REAL_GIT" "$@" < "$RETRY_LIST.again"
fi
exec "$REAL_GIT" "$@"
""")
  wrapper.chmod(0o755)
  requests = tmp_path / "requests"
  monkeypatch.setenv("RETRY_LIST", str(requests))
  real = shutil.which("git")
  assert real
  monkeypatch.setenv("REAL_GIT", real)
  monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
  source_command(device, "applicable", tip, ready)
  assert set(requests.read_text().splitlines()) == needed
  assert requests.read_bytes() == (tmp_path / "requests.again").read_bytes()
  assert not missing_source(cache, ready)


def test_partial_prebuilt_retries_and_refuses_unavailable_or_stale_tree(tmp_path):
  seed, remote, device, (_, ready, tip) = prebuilt_source(tmp_path)
  source_command(device, "get", "", "prebuilt")
  moved = tmp_path / "unavailable.git"
  remote.rename(moved)
  source_command(device, "applicable", tip, ready, ok=False)
  source_command(device, "status", tip, ok=False)
  moved.rename(remote)
  source_command(device, "get", "", "prebuilt")
  source_command(device, "applicable", tip, ready)
  git(seed, "commit", "--allow-empty", "-qm", "newer")
  git(seed, "push", str(remote), "ssikssik-rust")
  source_command(device, "import", ready, ok=False)
  assert git(device, "rev-parse", "origin/ssikssik-rust") == git(device, "rev-parse", "HEAD")


def test_prebuilt_pull_fetches_missing_blobs_in_one_request_without_moving_refs(tmp_path, monkeypatch):
  seed, _, device, (old, ready, tip) = prebuilt_source(tmp_path)
  git(device, "fetch", "--no-tags", "--filter=blob:limit=256k", "--", "origin", "ssikssik-rust")
  head = git(device, "rev-parse", "HEAD")
  fetch_head = (device / ".git/FETCH_HEAD").read_bytes()
  source_command(device, "materialize", "HEAD", ok=False)
  trace = tmp_path / "calls.json"
  monkeypatch.setenv("GIT_TRACE2_EVENT", str(trace))
  for _ in range(2):
    source_command(device, "materialize", ready)
  calls = [json.loads(line) for line in trace.read_text().splitlines()]
  assert len([c for c in calls if c.get("event") == "start" and "fetch" in c.get("argv", [])]) == 1
  assert git(device, "rev-parse", "origin/ssikssik-rust") == tip
  assert git(device, "rev-parse", "HEAD") == head
  assert (device / ".git/FETCH_HEAD").read_bytes() == fetch_head
  assert missing_source(device, old) and missing_source(device, tip)
  assert not missing_source(device, ready)
  assert git(device, "ls-tree", "-rl", ready) == git(seed, "ls-tree", "-rl", ready)


def test_prebuilt_unfiltered_remote_retains_compatibility(tmp_path):
  _, _, device, (_, _, tip) = prebuilt_source(tmp_path, filtering=False)
  source_command(device, "get", "", "prebuilt")
  source_command(device, "applicable", tip, tip)
  source_command(device, "import", tip)
  assert git(device, "rev-parse", "origin/ssikssik-rust") == tip
  assert not missing_source(device, tip)


def onroad_checkout(web_dispatcher, tmp_path, monkeypatch):
  from openpilot.selfdrive.ssikssik.server.services import git_download
  dispatcher, device, _ = web_dispatcher
  monkeypatch.setattr(git_download, "REPO", str(device))
  monkeypatch.setattr(git_status, "REPO_DIR", str(device))
  (device / "scripts").mkdir()
  script = Path(__file__).resolve().parents[5] / git_download.SCRIPT
  (device / git_download.SCRIPT).write_bytes(script.read_bytes())
  (tmp_path / "IsOffroad").write_bytes(b"0")
  (tmp_path / "IsOnroad").write_bytes(b"1")
  reboots = []
  monkeypatch.setattr(git_download, "request_reboot", lambda: reboots.append(True))
  monkeypatch.setattr(git_download, "write_git_pull_time", lambda: None)
  monkeypatch.setattr(dispatcher, "spawn_reboot", lambda: reboots.append(True))
  return dispatcher, device, reboots


@pytest.mark.parametrize("api", ["job", "sync"])
def test_driving_download_is_isolated_and_offroad_pull_reuses_objects(web_dispatcher, tmp_path, monkeypatch, api):
  dispatcher, device, reboots = onroad_checkout(web_dispatcher, tmp_path, monkeypatch)
  def snapshot():
    return {p: (p.stat().st_mtime_ns, p.read_bytes()) for p in device.rglob("*") if p.is_file()}

  before = snapshot()
  target = git(tmp_path / "seed", "rev-parse", "HEAD")
  onroad_status = asyncio.run(git_status.get_git_status())
  assert onroad_status["state"] == "ok" and onroad_status["download_only"] and onroad_status["target_head"] == target
  first = dispatch(dispatcher, api, "git_download")
  assert first == {"ok": True, "downloaded_head": target, "behind": 1, "reboot_required": False}, first
  objects = tmp_path / ".ssikssik-git-download/objects.git/objects"
  stored = {p: p.stat().st_mtime_ns for p in objects.rglob("*") if p.is_file()}
  assert stored and dispatch(dispatcher, api, "git_download") == first
  assert {p: p.stat().st_mtime_ns for p in objects.rglob("*") if p.is_file()} == stored
  assert snapshot() == before
  assert dispatch(dispatcher, api, "reboot", after_git_pull=True)["ok"]
  assert reboots == [True]
  reboots.clear()
  (tmp_path / "IsOnroad").write_bytes(b"0")
  (tmp_path / "IsOffroad").write_bytes(b"1")
  # Cached status refreshes download_only immediately onroad -> offroad.
  assert not asyncio.run(git_status.get_git_status())["download_only"]
  status = asyncio.run(git_status.get_git_status(force=True))
  assert status["counts_known"] and status["behind"] == 0 and not status["download_only"]
  assert status["downloaded_head"] == status["head"] == target
  assert status["active_head"] == git(device, "rev-parse", "HEAD")
  assert asyncio.run(git_status.pending_commits(status)) == []
  assert not git_state.git_reboot_pending()
  assert snapshot() == before
  transfers = []
  original = git_config.run_transfer

  def record(repo, argv, timeout):
    transfers.append(argv)
    return original(repo, argv, timeout)

  monkeypatch.setattr(git_config, "run_transfer", record)
  rc, output, sha = prepare_git_pull(str(device))
  assert not rc and sha == target, output
  assert not any(args[:2] == ["git", "fetch"] for args in transfers), transfers
  assert git(device, "show", f"{target}:version.txt") == "new"


def test_downloaded_status_tracks_only_newer_commits_and_rejects_stale_cache(web_dispatcher, tmp_path, monkeypatch):
  dispatcher, device, reboots = onroad_checkout(web_dispatcher, tmp_path, monkeypatch)
  seed, remote = tmp_path / "seed", tmp_path / "origin.git"
  base = git(device, "rev-parse", "HEAD")
  tip = dispatch(dispatcher, "job", "git_download")["downloaded_head"]
  git_status.clear_git_status_cache()
  status = asyncio.run(git_status.get_git_status())
  assert status["downloaded_head"] == tip and status["behind"] == 0 and status["download_only"]
  cache = tmp_path / ".ssikssik-git-download"
  (cache / "incomplete").touch()
  assert asyncio.run(git_status.get_git_status(force=True))["head"] == base
  (cache / "incomplete").unlink()

  push_commit(seed, remote, "later")
  status = asyncio.run(git_status.get_git_status(force=True))
  assert status["head"] == tip and not status["counts_known"] and "downloaded_head" not in status
  git(device, "fetch", "origin")
  status = asyncio.run(git_status.get_git_status(force=True))
  assert status["behind"] == 1 and "downloaded_head" not in status
  assert [entry["subject"] for entry in asyncio.run(git_status.pending_commits(status))] == ["later"]
  git(device, "remote", "set-url", "origin", str(remote))
  status = asyncio.run(git_status.get_git_status(force=True))
  assert status["head"] == base and status["behind"] == 2
  assert not reboots


def test_downloaded_preview_reads_pinned_local_commits_without_remote(web_dispatcher, tmp_path, monkeypatch):
  from openpilot.selfdrive.ssikssik.server.features.tools import routes

  dispatcher, device, reboots = onroad_checkout(web_dispatcher, tmp_path, monkeypatch)
  seed, remote = tmp_path / "seed", tmp_path / "origin.git"
  git(seed, "commit", "--allow-empty", "-m", "Pinned title", "-m", "First detail\n\nSecond detail")
  git(seed, "push", str(remote), "carrot-wip")
  tip = dispatch(dispatcher, "job", "git_download")["downloaded_head"]
  push_commit(seed, remote, "Not downloaded")
  newer = git(seed, "rev-parse", "HEAD")
  remote.rename(tmp_path / "offline.git")
  before = git(device, "show-ref")

  def preview(target, offset="0"):
    return asyncio.run(routes.api_tools_git_status(
      types.SimpleNamespace(query={"preview": "downloaded", "target": target, "offset": offset})))

  response = preview(tip)
  assert response.status == 200
  data = json.loads(response.body)
  assert data["downloaded_head"] == tip and data["behind"] == 2
  assert data["commits"][0]["subject"] == "Pinned title"
  assert data["commits"][0]["body"] == "First detail\n\nSecond detail"
  assert json.loads(preview(tip, "1").body)["commits"] == data["commits"][1:]
  assert preview(newer).status == 404
  assert preview("HEAD").status == 404
  (tmp_path / ".ssikssik-git-download/incomplete").touch()
  assert preview(tip).status == 404
  assert git(device, "show-ref") == before and not reboots


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("when", ["moving", "gear_changed", "parked", "changed_target", "bad_target", "unknown"])
def test_explicit_download_apply_and_reboot_guards(web_dispatcher, tmp_path, monkeypatch, api, when):
  dispatcher, device, reboots = onroad_checkout(web_dispatcher, tmp_path, monkeypatch)
  target = dispatch(dispatcher, api, "git_download")["downloaded_head"]
  checks = iter([True, True, False] if when == "gear_changed" else [when != "moving"] * 3)
  monkeypatch.setattr(dispatcher.git_download, "parked_now", lambda: next(checks))
  if when == "changed_target":
    push_commit(tmp_path / "seed", tmp_path / "origin.git", "later")
  if when == "bad_target":
    target = git(device, "rev-parse", "HEAD")
  if when == "unknown":
    (tmp_path / "IsOffroad").write_bytes(b"1")
    assert not asyncio.run(git_status.get_git_status())["download_only"]
    assert not dispatch(dispatcher, api, "git_download")["ok"]
  result = dispatch(dispatcher, api, "git_apply_reboot", target=target)
  allowed = when in ("moving", "gear_changed", "parked")
  assert result["ok"] == allowed, result
  assert reboots == ([True] if allowed else [])
  assert (device / "version.txt").read_text().strip() == ("new" if allowed else "old")


def test_parked_update_requires_fresh_valid_disengaged_and_stationary_signals():
  from openpilot.selfdrive.ssikssik.server.services.git_download import parked_sample, SERVICES

  class Signals(dict):
    seen = dict.fromkeys(SERVICES, True)
    valid = dict.fromkeys(SERVICES, True)
    alive = dict.fromkeys(SERVICES, True)
    logMonoTime = dict.fromkeys(SERVICES, 1)

  sm = Signals(carState=types.SimpleNamespace(gearShifter="park", standstill=True, canValid=True, vEgo=0),
               selfdriveState=types.SimpleNamespace(enabled=False, active=False),
               carControl=types.SimpleNamespace(latActive=False, longActive=False))
  assert parked_sample(sm, 1)
  assert not parked_sample(sm, 0) and not parked_sample(sm, 100_000_002)
  for name in SERVICES:
    for values in [sm.seen, sm.valid, sm.alive]:
      values[name] = False
      assert not parked_sample(sm, 1)
      values[name] = True
    for field, original in vars(sm[name]).items():
      setattr(sm[name], field, "drive" if field == "gearShifter" else not original)
      assert not parked_sample(sm, 1)
      setattr(sm[name], field, original)


def run_network_changes(monkeypatch, addresses):
  # First entry is the startup route. Each following entry is one poll.
  routes = iter(addresses)
  clock = 0

  def route():
    nonlocal clock
    clock += 1
    try:
      return next(routes)
    except StopIteration:
      raise asyncio.CancelledError from None

  monkeypatch.setattr(git_status, "_outbound_address", route)
  monkeypatch.setattr(git_status, "ROUTE_INTERVAL", 0)
  monkeypatch.setattr(git_status, "time", types.SimpleNamespace(monotonic=lambda: clock, time=lambda: clock))
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(git_status.git_status_loop(initial_delay=8))


def test_reconnect_rechecks_cached_failure_without_fetching(tmp_path, monkeypatch):
  from openpilot.common import repo_update
  monkeypatch.setattr(repo_update, "LOCK_PATH", str(tmp_path / "repo.lock"))
  _, remote, device = checkout(tmp_path)
  monkeypatch.setattr(git_status, "REPO_DIR", str(device))
  git(device, "remote", "set-url", "origin", str(tmp_path / "missing"))
  assert asyncio.run(git_status.get_git_status())["state"] == "fetch_error"
  git(device, "remote", "set-url", "origin", remote.as_uri())
  assert asyncio.run(git_status.get_git_status(force=True))["state"] == "fetch_error"
  before = git(device, "count-objects", "-v")
  run_network_changes(monkeypatch, [None, None, "192.0.2.2", "192.0.2.2"])
  assert git_status._cache["state"] == "ok" and git_status._retry_at == 0
  assert git(device, "count-objects", "-v") == before
  assert not (device / ".git/FETCH_HEAD").exists()


def test_reconnect_waits_for_idle_then_retries_once_and_ignores_stable_route(monkeypatch):
  calls = []
  states = iter(["busy", "onroad", "fetch_error", "ok"])

  async def check(*, force, retry):
    calls.append((git_status.time.monotonic(), retry))
    result = {"state": next(states)}
    monkeypatch.setattr(git_status, "_cache", result)
    return result

  monkeypatch.setattr(git_status, "get_git_status", check)
  run_network_changes(monkeypatch, [None] * 12 + ["192.0.2.2"] * 15 + ["2001:db8::2"] * 8)
  assert calls == [(13, True), (14, True), (15, True), (28, True)]


@pytest.mark.parametrize("url, probe", [("https://github.com/example/test", True), ("https://private.invalid/test", False)])
def test_git_timeout_only_probes_a_github_remote(monkeypatch, url, probe):
  async def git_command(args, **kwargs):
    if args[0] == "ls-remote":
      return 124, "Git transfer timeout"
    if args[:2] == ["remote", "get-url"]:
      return 0, url
    if args[:2] == ["config", "--get-all"]:
      return 0, "refs/heads/main"
    return 0, "true" if args[0] == "rev-parse" else "origin"

  monkeypatch.setattr(git_status, "_git", git_command)
  result = asyncio.run(git_status._read_status())
  assert result["state"] == "fetch_error" and url not in result["error"]
  assert git_status._github_unreachable(result) is probe


def test_mobile_data_recovery_on_same_hotspot_only_retries_once(tmp_path, monkeypatch):
  from openpilot.common import repo_update
  monkeypatch.setattr(repo_update, "LOCK_PATH", str(tmp_path / "repo.lock"))
  calls, probes = [], []

  async def read():
    calls.append(git_status.time.monotonic())
    return git_status._error_state("Could not resolve host: github.com", state="fetch_error")

  async def probe():
    probes.append(git_status.time.monotonic())
    return len(probes) > 1

  monkeypatch.setattr(git_status, "_read_status", read)
  monkeypatch.setattr(git_status, "_github_reachable", probe)
  run_network_changes(monkeypatch, ["192.0.2.2"] * 45)
  assert probes == [10, 15]
  assert calls == [9, 15]
  assert not git_status._github_unreachable({"state": "fetch_error", "error": "github.com: repository not found"})
  assert not git_status._github_unreachable({"state": "fetch_error", "error": "Could not resolve host: private"})


def test_github_probe_closes_without_writing_and_handles_timeout(monkeypatch):
  closed = []

  async def connect(host, port, **kwargs):
    assert (host, port) == ("github.com", 443)
    if closed:
      raise TimeoutError
    return None, types.SimpleNamespace(close=lambda: closed.append(True))

  monkeypatch.setattr(asyncio, "open_connection", connect)
  assert asyncio.run(git_status._github_reachable())
  assert closed == [True]
  assert not asyncio.run(git_status._github_reachable())


@pytest.mark.skipif(os.name == "nt", reason="device Bash transfer wrapper")
@pytest.mark.parametrize("kind, attempts, expected", [
  ("recover", 2, ""), ("network", 3, "통신 오류"), ("denied", 1, "접근 권한"), ("space", 1, "저장 공간"),
])
def test_git_transfer_progress_and_retry_policy(tmp_path, monkeypatch, kind, attempts, expected):
  fake = tmp_path / "git"
  fake.write_text(r"""#!/bin/sh
echo attempt >> attempts
echo 'fatal: https://secret.invalid/' >&2
case "$KIND" in
  recover)
    if [ "$(wc -l < attempts)" -gt 1 ]; then
      printf 'remote: Compressing objects: 99%%\rReceiving objects:  32%% (32/100), 1.24 MiB | 12.00 KiB/s\r' >&2
      sleep 0.7
      exit 0
    fi ;;
  denied) echo 'fatal: Authentication failed' >&2; exit 1 ;;
  space) echo 'fatal: No space left on device' >&2; exit 1 ;;
esac
echo 'error: RPC failed; curl 56 Connection reset by peer' >&2
exit 1
""")
  fake.chmod(0o755)
  monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
  monkeypatch.setenv("KIND", kind)
  samples = []

  async def transfer():
    async with git_transfer.watch_git_transfer(samples.append):
      return await git_transfer.transfer_thread(git_transfer.run_transfer, str(tmp_path), ["git", "fetch", "origin"], 15)

  rc, message = asyncio.run(transfer())
  assert bool(rc) == bool(expected) and expected in message
  assert len((tmp_path / "attempts").read_text().splitlines()) == attempts
  assert "secret" not in message + repr(samples)
  if kind == "recover":
    assert "git:retry 1" in samples
    assert "git:receive 32 1.24 MiB | 12.00 KiB/s" in samples
  assert not git_transfer.STATUS_FILE.get()


def test_pull_timeout_reports_phase_without_installing(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  before = git(device, "rev-parse", "HEAD")
  original = git_config.run_transfer

  def timeout_fetch(repo, argv, timeout):
    if argv[:2] == ["git", "fetch"]:
      assert timeout == 600
      return 124, "timeout"
    return original(repo, argv, timeout)

  monkeypatch.setattr(git_config, "run_transfer", timeout_fetch)
  rc, message, target = prepare_git_pull(str(device))
  assert rc and "10분" in message and not target
  assert git(device, "rev-parse", "HEAD") == before
