"""Bounded, offroad-only remote Git commands under the checkout lock."""
from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from contextvars import ContextVar
import os
from pathlib import Path
import re
import signal
import stat
import subprocess
import tempfile
from threading import Event
import time

from openpilot.common.async_process import process_group_kwargs
from openpilot.common.repo_update import git_process_running

PARAMS_DIR = Path("/data/params/d")
_cancel: ContextVar[Event | None] = ContextVar("git_transfer_cancel", default=None)
_allow_onroad: ContextVar[bool] = ContextVar("git_transfer_allow_onroad", default=False)


GIT_DOWNLOAD_SECONDS = 600
DOWNLOAD_TIMEOUT = "Git 다운로드가 10분을 초과했습니다. 네트워크를 확인한 뒤 다시 시도해 주세요."
STATUS_FILE: ContextVar[str] = ContextVar("git_transfer_status", default="")


@asynccontextmanager
async def watch_git_transfer(report):
  """Only the server chooses the per-job file. Never mix progress with a Git receipt."""
  try:
    directory = tempfile.TemporaryDirectory()
  except OSError:
    yield
    return
  with directory:
    path = Path(directory.name) / "progress"

    async def watch():
      previous = ""
      while True:
        await asyncio.sleep(0.25)
        try:
          sample = path.read_text(encoding="ascii").strip()
        except (OSError, UnicodeError):
          continue
        if sample.startswith("git:") and sample != previous:
          report(sample)
          previous = sample

    token = STATUS_FILE.set(str(path))
    task = asyncio.create_task(watch())
    try:
      yield
    finally:
      STATUS_FILE.reset(token)
      task.cancel()
      await asyncio.gather(task, return_exceptions=True)


def local_git(*args: str) -> list[str]:
  # Partial clones can fetch missing objects even during log or rev-list.
  # Block transports, including on versions predating GIT_NO_LAZY_FETCH.
  if os.name == "nt":
    return ["git", "-c", "protocol.allow=never", *args]
  return ["env", "GIT_ALLOW_PROTOCOL=", "GIT_NO_LAZY_FETCH=1", "git", *args]


def git_onroad() -> bool:
  try:
    return (PARAMS_DIR / "IsOnroad").read_bytes() == b"1" and (PARAMS_DIR / "IsOffroad").read_bytes() == b"0"
  except OSError:
    return False


def git_offroad() -> bool:
  """Require both manager flags. Boot and contradictory values are not offroad."""
  try:
    return (PARAMS_DIR / "IsOffroad").read_bytes() == b"1" and (PARAMS_DIR / "IsOnroad").read_bytes() == b"0"
  except OSError:
    return False


def git_road_known() -> bool:
  """Require a confirmed offroad or onroad state; reject boot/corrupt flags."""
  return git_offroad() or git_onroad()


async def transfer_thread(function, *args, allow_onroad: bool = False, **kwargs):
  """Signal cancellation to the worker and wait for all Git children before unlocking."""
  cancelled = Event()
  token = _cancel.set(cancelled)
  onroad_token = _allow_onroad.set(allow_onroad)
  try:
    task = asyncio.create_task(asyncio.to_thread(function, *args, **kwargs))
    try:
      return await asyncio.shield(task)
    except asyncio.CancelledError:
      cancelled.set()
      await asyncio.shield(task)
      raise
  finally:
    _allow_onroad.reset(onroad_token)
    _cancel.reset(token)


def _pack_snapshot(directory: Path) -> set[str] | None:
  try:
    if any(path.is_symlink() for path in (directory, directory.parent, directory.parent.parent)):
      return None
    return set(os.listdir(directory))
  except OSError:
    return None


def _cleanup_failed_pack(directory: Path, before: set[str] | None) -> None:
  # This device checkout has a real .git directory. Leave worktrees, symlinks,
  # ambiguous concurrent writers and anything that predates this fetch alone.
  if before is None:
    return
  names = [name for name in (_pack_snapshot(directory) or set()) - before if re.fullmatch(r"tmp_pack_[a-zA-Z0-9]{6}", name)]
  if len(names) != 1 or git_process_running():
    return
  path = directory / names[0]
  try:
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
      return
    time.sleep(0.1)
    after = path.lstat()
    if (info == after and info.st_mtime_ns == after.st_mtime_ns and not git_process_running()):
      path.unlink()
  except OSError:
    pass


def run_transfer(repo_dir: str, argv: list[str], timeout: float) -> tuple[int, str]:
  """Run only remote commands. Stop the whole transport group on timeout or ignition."""
  cancelled = _cancel.get()

  def stopped():
    # During manual startup recovery the manager has not written these flags.
    # Every web operation uses transfer_thread, which supplies the guard.
    # Manual git_pull opts in via allow_onroad while preserving cancel/timeout.
    return cancelled is not None and (cancelled.is_set() or (not _allow_onroad.get() and not git_offroad()))

  if stopped():
    return 125, "Git transfer requires offroad"
  packs = Path(repo_dir) / ".git/objects/pack"
  before = _pack_snapshot(packs) if argv[:2] == ["git", "fetch"] else None
  if os.name != "nt" and (argv[:2] == ["git", "fetch"] or argv[:3] == ["git", "ls-remote", "--heads"]):
    script = Path(__file__).resolve().parents[5] / "scripts/ssikssik_git_download.sh"
    argv = ["bash", str(script), "transfer", STATUS_FILE.get(), *argv[1:]]
  deadline = time.monotonic() + timeout
  with subprocess.Popen(argv, cwd=repo_dir, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        env={**os.environ, "GIT_TERMINAL_PROMPT": "0"}, **process_group_kwargs()) as proc:
    while True:
      try:
        output, _ = proc.communicate(timeout=0.25)
        rc = proc.returncode
        message = output.decode("utf-8", "replace").strip()
        if not rc and stopped():
          rc, message = 125, "Git transfer requires offroad"
        break
      except subprocess.TimeoutExpired:
        if stopped():
          rc, message = 125, "Git transfer interrupted"
        elif time.monotonic() >= deadline:
          rc, message = 124, "Git transfer timeout"
        else:
          continue
        try:
          if os.name == "nt":
            proc.kill()
          else:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
          pass
        proc.communicate()
        break
  if rc:
    _cleanup_failed_pack(packs, before)
  return rc, message
