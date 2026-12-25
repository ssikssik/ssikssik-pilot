"""Owner-only offroad worker. The owner marker is never a shared setting."""
import argparse
import fcntl
import hashlib
import os
import re
import secrets
import stat
import sys
import time

import requests

from .client import ArchiveClient, ArchiveConflict, ArchiveError, ArchiveQuota
from .device import Device, StateError, _directory
from .settings import OwnerDevice

_LOG_FILE = "worker.log"
_LOG_ROTATED = "worker.log.1"
_LOG_MAX_BYTES = 64 * 1024
_STATUS_REPEAT_S = 1800.0
_SAFE_ARCHIVE_REASONS = frozenset({
  "archive disappeared",
  "daily quota reached",
  "invalid NAS response",
  "invalid disk receipt",
  "NAS verification unavailable",
  "no remaining segment could be stored",
  "unregistered device",
})


def _safe_reason(exc: BaseException) -> str:
  """Extract only static, allowlisted error reasons. Never log IDs, tokens, URLs or response text."""
  if isinstance(exc, StateError):
    return exc.reason
  if isinstance(exc, ArchiveError):
    msg = str(exc)
    if msg in _SAFE_ARCHIVE_REASONS or re.fullmatch(r"HTTP \d{3}", msg):
      return f"{type(exc).__name__}: {msg}"
    return type(exc).__name__
  if isinstance(exc, OSError) and exc.errno is not None:
    return f"{type(exc).__name__}({exc.errno})"
  return type(exc).__name__


def _log_prefix(device: OwnerDevice) -> str:
  stamp = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
  try:
    up = float((device.proc / "uptime").read_bytes().split()[0])
    return f"{stamp} up={int(up)}s"
  except (OSError, ValueError, IndexError):
    return stamp


def _append_persistent_log(device: OwnerDevice, line: str) -> None:
  """Write a bounded, reboot-surviving status line under device.config without ever failing archiving."""
  try:
    with _directory(device.config) as folder:
      folder_info = os.fstat(folder)
      if folder_info.st_uid != os.geteuid():
        return
      try:
        info = os.stat(_LOG_FILE, dir_fd=folder, follow_symlinks=False)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
          return
        if info.st_size >= _LOG_MAX_BYTES:
          os.replace(_LOG_FILE, _LOG_ROTATED, src_dir_fd=folder, dst_dir_fd=folder)
      except FileNotFoundError:
        pass
      fd = os.open(_LOG_FILE, os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_NOFOLLOW, 0o600, dir_fd=folder)
      try:
        info = os.fstat(fd)
        if stat.S_ISREG(info.st_mode) and info.st_nlink == 1:
          os.write(fd, (line + "\n").encode("utf-8"))
      finally:
        os.close(fd)
  except OSError:
    pass


def _log(device: OwnerDevice, message: str) -> None:
  print(message, flush=True)
  _append_persistent_log(device, f"{_log_prefix(device)} {message}")


def registration_code(device):
  meta = device.metadata()
  return hashlib.sha256(f"{meta['carName']} {meta['dongleId']}".encode()).hexdigest()


def enable(device, http):
  owner = device.identity()
  initial = Device.session(device, owner)
  ArchiveClient(http, device.metadata())  # No marker if the NAS is still running the old server.
  if initial != Device.session(device, owner):
    raise ValueError("state changed during enrollment")
  device.config.mkdir(mode=0o700, exist_ok=True)
  with _directory(device.config) as folder:
    fcntl.flock(folder, fcntl.LOCK_EX)
    try:
      device.enrolled()
      return
    except FileNotFoundError:
      pass
    # Publish only a complete marker. A partial file would leave the ordinary
    # deleter enabled while the owner thinks retention has been activated.
    pending = "." + secrets.token_hex(16)
    fd = os.open(pending, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600, dir_fd=folder)
    try:
      with os.fdopen(fd, "wb") as output:
        output.write(owner.encode() + b"\n")
        output.flush()
        os.fsync(output.fileno())
      if initial != Device.session(device, owner):
        raise ValueError("state changed during enrollment")
      os.rename(pending, "owner.sha256", src_dir_fd=folder, dst_dir_fd=folder)
      os.fsync(folder)
    finally:
      try:
        os.unlink(pending, dir_fd=folder)
      except FileNotFoundError:
        pass
    device.enrolled()


def archive_segment(device, owner, session, segment, client):
  args = (owner, session, segment)
  snapshot = device.snapshot(*args)
  hashes = device.hashes(*args, snapshot)
  # After a disconnect, reuse only files that the NAS can still read back.
  for name, digest in hashes.items():
    size = snapshot[name][0]
    device._guard(owner, session)
    if not client.file(segment, name, size, digest):
      device._guard(owner, session)
      client.file(segment, name, size, digest, device.chunks(*args, snapshot, name))
  device._guard(owner, session)
  client.complete(segment, hashes)
  # A completion record cannot authorize deletion. Check every final NAS
  # path again, then rehash every source on the same offroad session.
  for name, digest in hashes.items():
    device._guard(owner, session)
    if not client.file(segment, name, snapshot[name][0], digest):
      raise ArchiveError("archive disappeared")
  device.remove(*args, snapshot, hashes)


def drain(device, http):
  owner = device.enrolled()
  session = device.session(owner)
  segments = device.listing(owner, session)
  if not segments:
    return 0
  client = ArchiveClient(http, device.metadata())
  done = 0
  conflicts = 0
  for segment in segments:
    device._guard(owner, session)
    try:
      archive_segment(device, owner, session, segment, client)
    except ArchiveConflict:
      # A conflicting immutable file must not starve later segments.
      conflicts += 1
      continue
    done += 1
  if conflicts and not done:
    raise ArchiveConflict("no remaining segment could be stored")
  return done


def main():
  parser = argparse.ArgumentParser()
  action = parser.add_mutually_exclusive_group()
  action.add_argument("--registration-code", action="store_true", help="NAS에 등록할 코드만 표시합니다.")
  action.add_argument("--enable", action="store_true", help="이 콤마만 자동 보관에 등록합니다.")
  action.add_argument("--once", action="store_true", help="종료된 구간을 한 차례 확인합니다.")
  args = parser.parse_args()
  device = OwnerDevice()
  if args.registration_code:
    print(registration_code(device))
    return
  with requests.Session() as http:
    http.trust_env = False
    if args.enable:
      enable(device, http)
      print("기기 등록과 NAS 검증 기능 확인을 마쳤습니다.")
      return
    device.enrolled()
    with (device.config / "worker.lock").open("a") as lock:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      backoff = 30
      last_status = None
      last_status_mono = 0.0

      def log_status(key, message):
        nonlocal last_status, last_status_mono
        now_mono = time.monotonic()
        if key != last_status or (now_mono - last_status_mono) >= _STATUS_REPEAT_S:
          _log(device, message)
          last_status = key
          last_status_mono = now_mono

      while True:
        try:
          count = drain(device, http)
          if count:
            _log(device, f"NAS 검증 후 주행 {count}개 구간 정리 완료")
            last_status = None
          else:
            skips = getattr(device, "last_skip_summary", {})
            if skips:
              items = tuple(sorted(skips.items()))
              summary = ", ".join(f"{k}={v}" for k, v in items)
              log_status(("skipped", items), f"보관 대기 중 (건너뛴 구간: {summary})")
            else:
              log_status(("idle",), "보관 대상 구간 없음")
          backoff = 30
        except (ArchiveError, OSError, ValueError, RuntimeError) as exc:
          if args.once:
            raise
          # Never log device IDs, session tokens, URLs or server response text.
          if isinstance(exc, ArchiveQuota):
            backoff = 86400 - time.time_ns() // 1_000_000_000 % 86400 + 30
            _log(device, "하루 전송 한도를 소진해 다음 UTC 날짜에 재시도합니다.")
            last_status = None
          elif isinstance(exc, ValueError):
            reason = _safe_reason(exc)
            log_status(("hold", reason), f"보관 보류 중 ({reason})")
            backoff = 30
          else:
            _log(device, f"보관 재시도 대기 중 ({_safe_reason(exc)})")
            last_status = None
            backoff = min(backoff * 2, 900)
        if args.once:
          return
        time.sleep(backoff)


if __name__ == "__main__":
  try:
    main()
  except (ArchiveError, OSError, ValueError, RuntimeError) as error:
    print(f"자동 보관을 시작할 수 없습니다 ({_safe_reason(error)}). 기기 등록, 정차 상태, NAS 버전을 확인하세요.", file=sys.stderr)
    sys.exit(1)
