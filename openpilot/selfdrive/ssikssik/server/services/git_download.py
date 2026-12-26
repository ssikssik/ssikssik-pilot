"""Manual, isolated Get and an independent, explicit apply-and-reboot request."""
from __future__ import annotations

import re
import time

from openpilot.common.async_process import run_process
from openpilot.common.time_helpers import boottime_ns
from .git_state import write_git_pull_time
from .git_status import clear_git_status_cache
from .git_transfer import DOWNLOAD_TIMEOUT, GIT_DOWNLOAD_SECONDS, STATUS_FILE, git_onroad, git_road_known, local_git

REPO = "/data/openpilot"
SCRIPT = "scripts/ssikssik_git_download.sh"
PARK_REQUIRED = "P단 정차 및 주행 보조 해제 상태를 확인할 수 없습니다."
ROAD_STATE_REQUIRED = "시동 상태를 확인할 수 없어 업데이트를 중단했습니다."
SERVICES = ("carState", "selfdriveState", "carControl")


def parked_sample(sm, now_ns: int) -> bool:
  from openpilot.selfdrive.ssikssik.obd.diag import is_parked

  if not all(sm.seen[name] and sm.valid[name] and sm.alive[name]
             and 0 <= now_ns - sm.logMonoTime[name] <= 100_000_000 for name in SERVICES):
    return False
  car, drive, control = (sm[name] for name in SERVICES)
  return (car.canValid and is_parked(car) and abs(car.vEgo) < 0.1 and not drive.enabled and not drive.active
          and not control.latActive and not control.longActive)


def parked_now() -> bool:
  try:
    import openpilot.cereal.messaging as messaging
    sm = messaging.SubMaster(list(SERVICES))
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
      sm.update(50)
      if all(sm.seen[name] for name in SERVICES):
        return parked_sample(sm, boottime_ns())
  except Exception:
    return False
  return False


async def command(argv: list[str], seconds: int) -> str:
  rc, out = await run_process(argv, cwd=REPO, timeout=seconds)
  if rc:
    raise RuntimeError(out or "Git command failed")
  return out


def request_reboot() -> None:
  from openpilot.common.params import Params
  Params().put_bool("DoReboot", True)


async def run(action: str, body: dict) -> dict:
  if action == "git_download":
    if not git_onroad():
      raise RuntimeError("시동 상태가 변경되었습니다. 새로고침 후 다시 시도하세요.")
    try:
      output = await command(["nice", "-n", "15", "bash", SCRIPT, "get", STATUS_FILE.get()], GIT_DOWNLOAD_SECONDS)
    except TimeoutError as exc:
      raise RuntimeError(DOWNLOAD_TIMEOUT) from exc
    match = re.fullmatch(r"([0-9a-f]{40}) ([0-9]+)", output)
    if not match:
      raise RuntimeError("Invalid download result")
    clear_git_status_cache()
    return {"ok": True, "downloaded_head": match[1], "behind": int(match[2]), "reboot_required": False}

  if not git_road_known():
    raise RuntimeError(ROAD_STATE_REQUIRED)
  target = body.get("target")
  if action != "git_apply_reboot" or not isinstance(target, str) or not re.fullmatch(r"[0-9a-f]{40}", target):
    raise RuntimeError("Invalid download target")
  await command(["bash", SCRIPT, "import", target], 60)
  # Unlike the regular offroad recovery path, never discard local edits here.
  await command(local_git("-c", "core.hooksPath=/dev/null", "merge", "--ff-only", "--no-autostash", target), 120)
  clear_git_status_cache()
  if await command(local_git("rev-parse", "HEAD"), 10) != target:
    raise RuntimeError("Git update target mismatch")
  write_git_pull_time()
  request_reboot()
  return {"ok": True, "out": "reboot requested"}
