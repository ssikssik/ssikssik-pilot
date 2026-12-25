"""Identify and revalidate closed drive segments on the enrolled device."""

import hashlib
import math
import os
import re
import stat
import struct
import time
from contextlib import contextmanager, nullcontext
from pathlib import Path


_SEGMENT = re.compile(r"[0-9a-f]{8}--[0-9a-f]{10}--(?:0|[1-9][0-9]{0,9})")
_REQUIRED = {"rlog.zst", "qlog.zst"}
_ALLOWED = _REQUIRED | {"fcamera.hevc", "ecamera.hevc", "dcamera.hevc", "qcamera.ts"}
_LOCK_ALLOWED = {f"{name.removesuffix('.zst')}.lock" for name in _ALLOWED}
_STALE_LOCK_MIN_AGE_S = 3600
_OFFROAD_STABLE_S = 60
_READ = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK
_BLOCK = 256 * 1024
_MSGQ_HEADER_LEN = 24


class StateError(ValueError):
  """Fixed, log-safe reason why the device is not ready to archive."""
  def __init__(self, reason: str):
    super().__init__(reason)
    self.reason = reason


def _metadata(info):
  return [info.st_size, info.st_mtime_ns, info.st_dev, info.st_ino]


def _check(condition, reason):
  if not condition:
    raise StateError(reason)


@contextmanager
def _directory(path, parent=None):
  fd = os.open(path, _READ | os.O_DIRECTORY, dir_fd=parent)
  try:
    yield fd
  finally:
    os.close(fd)


class Device:
  def __init__(self, data=Path("/data"), proc=Path("/proc"), shm=Path("/dev/shm")):
    self.data = Path(data)
    self.proc = Path(proc)
    self.shm = Path(shm)
    self.root = self.data / "media/0/realdata"
    self._observed_offroad = None
    self._flag_min_mtime_ns = None
    self.last_skip_summary: dict[str, int] = {}

  def identity(self) -> str:
    keys = [word.partition(b"=")[2] for word in (self.proc / "cmdline").read_bytes().split() if word.startswith(b"androidboot.serialno=")]
    _check(len(keys) == 1 and keys[0].lower() not in (b"", b"none", b"unknown") and b"=" not in keys[0], "missing or ambiguous serial")
    return hashlib.sha256(keys[0]).hexdigest()

  def _raw_uptime(self) -> float:
    uptime = float((self.proc / "uptime").read_bytes().split()[0])
    _check(math.isfinite(uptime) and uptime >= 0, "device starting")
    return uptime

  def _uptime(self) -> float:
    uptime = self._raw_uptime()
    _check(uptime >= 90, "device starting")
    return uptime

  @staticmethod
  def _is_manager_argv(argv: list[bytes]) -> bool:
    if not argv:
      return False
    exe = os.path.basename(argv[0])
    if exe == b"openpilot-manager":
      return not any(arg in (b"--inspect", b"--check-services", b"--help", b"-h") for arg in argv[1:])
    if exe.startswith(b"python"):
      return any(os.path.basename(arg) == b"manager.py" for arg in argv[1:]) or b"openpilot.system.manager.manager" in argv[1:]
    return False

  def _manager_shm_path(self) -> Path | None:
    prefix = os.environ.get("OPENPILOT_PREFIX", "")
    if prefix:
      if "/" in prefix or "\\" in prefix or prefix in (".", ".."):
        return None
      return self.shm / f"msgq_{prefix}" / "managerState"
    return self.shm / "msgq_managerState"

  def _manager_active_this_boot(self) -> bool:
    # /dev/shm/msgq_managerState lives on RAM-only tmpfs (cleared on every boot)
    # and only gets a non-zero write_pointer/write_uid after manager writes the
    # initial offroad flags and starts publishing managerState in this boot.
    shm_path = self._manager_shm_path()
    if shm_path is None:
      return False
    try:
      fd = os.open(shm_path, _READ)
    except OSError:
      return False
    try:
      info = os.fstat(fd)
      if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_size < _MSGQ_HEADER_LEN:
        return False
      header = os.read(fd, _MSGQ_HEADER_LEN)
      if len(header) < _MSGQ_HEADER_LEN:
        return False
      _, write_pointer, write_uid = struct.unpack("<QQQ", header)
      if write_pointer == 0 or write_uid == 0:
        return False
    except OSError:
      return False
    finally:
      os.close(fd)

    me = os.geteuid()
    for process in self.proc.iterdir():
      if not process.name.isdecimal():
        continue
      try:
        if process.lstat().st_uid != me:
          continue
        try:
          status = (process / "status").read_bytes()
        except FileNotFoundError:
          status = b""
        if b"\nState:\tZ" in status or status.startswith(b"State:\tZ"):
          continue
        raw = (process / "cmdline").read_bytes()
      except OSError:
        continue
      argv = [part for part in raw.split(b"\x00") if part]
      if self._is_manager_argv(argv):
        return True
    return False

  def session(self, owner: str) -> str:
    _check(owner == self.identity(), "wrong device")
    uptime = self._raw_uptime()
    boot = (self.proc / "sys/kernel/random/boot_id").read_bytes().strip()
    _check(boot, "missing boot ID")
    token = hashlib.sha256(boot + owner.encode())
    # The manager publishes both flags before it finishes stopping loggerd.
    # A replacement of either flag invalidates all outstanding operations.
    flag_state = []
    flag_mtimes_ns = []
    for name, value in (("IsOnroad", b"0"), ("IsOffroad", b"1")):
      path = self.data / "params/d" / name
      try:
        fd = os.open(path, _READ)
      except OSError:
        self._observed_offroad = None
        self._flag_min_mtime_ns = None
        raise
      with os.fdopen(fd, "rb") as f:
        info = os.fstat(f.fileno())
        if not (stat.S_ISREG(info.st_mode) and f.read(2) == value):
          self._observed_offroad = None
          self._flag_min_mtime_ns = None
          raise StateError("not offroad")
        _check(os.path.samestat(info, path.lstat()), "state changed")
        meta = (tuple(_metadata(info)), info.st_ctime_ns)
        flag_state.append(meta)
        flag_mtimes_ns.append(info.st_mtime_ns)
        token.update(repr((_metadata(info), info.st_ctime_ns)).encode())
    state_key = (boot, tuple(flag_state))
    manager_active = self._manager_active_this_boot()
    if manager_active:
      prev = self._observed_offroad
      if prev is None or prev[0] != state_key or uptime < prev[1]:
        self._observed_offroad = (state_key, uptime)
    else:
      self._observed_offroad = None

    _check(uptime >= 90, "device starting")
    now_ns = time.time_ns()
    wall_ok = all(_OFFROAD_STABLE_S <= (now_ns - mtime_ns) / 1_000_000_000 <= uptime for mtime_ns in flag_mtimes_ns)
    if not wall_ok:
      # When NTP/RTC steps the wall clock after manager writes IsOnroad/IsOffroad,
      # fall back to pure monotonic (/proc/uptime = CLOCK_BOOTTIME) stability
      # gated on proof that manager is active and published in this boot.
      _check(self._observed_offroad is not None and self._observed_offroad[0] == state_key, "offroad transition or stale boot state")
      _check(uptime - self._observed_offroad[1] >= _OFFROAD_STABLE_S, "waiting for monotonic offroad stability")

    self._flag_min_mtime_ns = min(flag_mtimes_ns)
    return token.hexdigest()

  def _guard(self, owner, session):
    _check(self.session(owner) == session, "offroad session changed")

  @contextmanager
  def _root(self):
    # Anchor every operation below the log root, without following directory links.
    with _directory(self.data) as data, _directory("media", data) as media, _directory("0", media) as zero, _directory("realdata", zero) as root:
      yield root

  @staticmethod
  def _cap_prm(process: Path) -> int | None:
    try:
      for line in (process / "status").read_text().splitlines():
        if line.startswith("CapPrm:"):
          return int(line.split(":", 1)[1].strip(), 16)
    except (FileNotFoundError, ProcessLookupError, PermissionError, ValueError):
      return None
    return None

  def _unreadable_process_allowed(self, process: Path) -> bool:
    me = os.geteuid()
    if process.lstat().st_uid != me:
      return True
    if (process / "fd").lstat().st_uid != me:
      return True
    my_caps = self._cap_prm(self.proc / "self")
    proc_caps = self._cap_prm(process)
    return my_caps is not None and proc_caps is not None and bool(proc_caps & ~my_caps)

  def _busy(self):
    """Collect open route paths once per inspection, never per transfer block."""
    busy = set()
    prefix = str(self.root.resolve(strict=True)) + "/"
    for process in self.proc.iterdir():
      if not process.name.isdecimal():
        continue
      try:
        for fd in (process / "fd").iterdir():
          try:
            target = os.readlink(fd)
          except FileNotFoundError:
            continue
          # The verifier itself holds an open directory descriptor.
          if target.startswith(prefix):
            segment, slash, _ = target[len(prefix):].partition("/")
            if slash:
              busy.add(segment)
      except (FileNotFoundError, ProcessLookupError):
        continue
      except PermissionError:
        # Other users' descriptors and non-dumpable or elevated-capability
        # login/session helpers (e.g. sshd, sd-pam, systemd --user) cannot be
        # inspected by the unprivileged worker; still fail closed on ordinary
        # same-UID processes such as openpilot/loggerd.
        try:
          if not self._unreadable_process_allowed(process):
            raise
        except (FileNotFoundError, ProcessLookupError):
          continue
    return busy

  def _stale_lock_info(self, directory, name, uptime, now_ns):
    _check(name in _LOCK_ALLOWED, "unknown lock file")
    info = os.stat(name, dir_fd=directory, follow_symlinks=False)
    _check(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_size == 0, "active or unsafe lock file")
    age_s = (now_ns - info.st_mtime_ns) / 1_000_000_000
    boot_bound_ns = now_ns - int(uptime * 1_000_000_000)
    if self._flag_min_mtime_ns is not None and self._flag_min_mtime_ns < boot_bound_ns:
      # Forward wall-clock jump detected since boot: any lock created near or after
      # the pre-jump boot floor may belong to the current boot, so fail closed.
      boot_bound_ns = self._flag_min_mtime_ns - _STALE_LOCK_MIN_AGE_S * 1_000_000_000
    _check(info.st_mtime_ns < boot_bound_ns and age_s >= _STALE_LOCK_MIN_AGE_S, "current-boot or recent lock file")
    return info

  def _files(self, root, segment, directory):
    _check(os.path.samestat(os.fstat(root), self.root.lstat()), "log root replaced")
    _check(os.path.samestat(os.fstat(directory), os.stat(segment, dir_fd=root, follow_symlinks=False)), "segment replaced")
    names = set(os.listdir(directory))
    _check(_REQUIRED <= names <= _ALLOWED | _LOCK_ALLOWED, "locked, incomplete or unknown segment")
    data_names = names & _ALLOWED
    lock_names = names - _ALLOWED
    if lock_names:
      uptime = self._uptime()
      now_ns = time.time_ns()
      for lock_name in sorted(lock_names):
        self._stale_lock_info(directory, lock_name, uptime, now_ns)
    result = {}
    for name in sorted(data_names):
      info = os.stat(name, dir_fd=directory, follow_symlinks=False)
      _check(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_size > 0, "unsafe or empty file")
      _check(time.time_ns() - info.st_mtime_ns >= 10_000_000_000, "file still settling")
      result[name] = _metadata(info)
    return result

  def listing(self, owner, session) -> list[str]:
    self._guard(owner, session)
    ready = []
    skips: dict[str, int] = {}
    with self._root() as root:
      busy = self._busy()
      for segment in os.listdir(root):
        if not _SEGMENT.fullmatch(segment):
          continue
        if segment in busy:
          skips["segment in use"] = skips.get("segment in use", 0) + 1
          continue
        try:
          with _directory(segment, root) as directory:
            self._files(root, segment, directory)
        except StateError as exc:
          skips[exc.reason] = skips.get(exc.reason, 0) + 1
          continue
        except OSError as exc:
          key = f"OSError({exc.errno})" if exc.errno is not None else "OSError"
          skips[key] = skips.get(key, 0) + 1
          continue
        except ValueError:
          skips["ValueError"] = skips.get("ValueError", 0) + 1
          continue
        ready.append(segment)
    self._guard(owner, session)
    self.last_skip_summary = skips
    return sorted(ready, key=lambda name: (name[:20], int(name[22:])))

  def snapshot(self, owner, session, segment) -> dict[str, list[int]]:
    self._guard(owner, session)
    _check(_SEGMENT.fullmatch(segment), "invalid segment name")
    with self._root() as root, _directory(segment, root) as directory:
      _check(segment not in self._busy(), "segment in use")
      files = self._files(root, segment, directory)
    self._guard(owner, session)
    return files

  def chunks(self, owner, session, segment, snapshot, name):
    self._guard(owner, session)
    _check(_SEGMENT.fullmatch(segment) and name in snapshot and name in _ALLOWED, "invalid path")
    with self._root() as root, _directory(segment, root) as directory:
      _check(self._files(root, segment, directory) == snapshot, "segment changed")
      with os.fdopen(os.open(name, _READ, dir_fd=directory), "rb") as f:
        info = os.fstat(f.fileno())
        _check(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and _metadata(info) == snapshot[name], "file replaced")
        remaining = info.st_size
        while remaining:
          self._guard(owner, session)
          chunk = f.read(min(remaining, _BLOCK))
          _check(chunk, "short read")
          remaining -= len(chunk)
          yield chunk
        _check(_metadata(os.fstat(f.fileno())) == snapshot[name], "file changed")
      _check(self._files(root, segment, directory) == snapshot, "segment changed")
      self._guard(owner, session)

  def hashes(self, owner, session, segment, snapshot) -> dict[str, str]:
    digests = {}
    for name in sorted(snapshot):
      digest = hashlib.sha256()
      for block in self.chunks(owner, session, segment, snapshot, name):
        digest.update(block)
      digests[name] = digest.hexdigest()
    _check(self.snapshot(owner, session, segment) == snapshot, "segment changed")
    return digests

  def cleanup_lock(self):
    return nullcontext()

  def remove(self, owner, session, segment, snapshot, digests) -> None:
    self._guard(owner, session)
    _check(_SEGMENT.fullmatch(segment), "invalid segment name")
    _check(isinstance(digests, dict) and digests and digests.keys() == snapshot.keys(), "missing verification")
    with self._root() as root, _directory(segment, root) as directory:
      current = self.hashes(owner, session, segment, snapshot)
      _check(self._files(root, segment, directory) == snapshot, "segment changed")
      _check(current == digests, "archive digest mismatch")
      with self.cleanup_lock():
        _check(segment not in self._busy(), "segment in use")
        self._guard(owner, session)
        names = set(os.listdir(directory))
        _check(set(snapshot) <= names, "segment changed during cleanup")
        stale_locks = sorted(names - set(snapshot))
        remaining_locks = set(stale_locks)
        for lock_name in stale_locks:
          self._guard(owner, session)
          _check(os.path.samestat(os.fstat(directory), os.stat(segment, dir_fd=root, follow_symlinks=False)), "segment moved")
          _check(segment not in self._busy(), "segment in use")
          _check(set(os.listdir(directory)) == set(snapshot) | remaining_locks, "segment changed during cleanup")
          self._stale_lock_info(directory, lock_name, self._uptime(), time.time_ns())
          os.unlink(lock_name, dir_fd=directory)
          remaining_locks.remove(lock_name)
        # Keep the route data until the videos are removed. No recursive removal.
        remaining = set(snapshot)
        for name in sorted(snapshot, key=lambda item: (item in _REQUIRED, item)):
          self._guard(owner, session)
          _check(os.path.samestat(os.fstat(directory), os.stat(segment, dir_fd=root, follow_symlinks=False)), "segment moved")
          _check(set(os.listdir(directory)) == remaining, "segment changed during cleanup")
          info = os.stat(name, dir_fd=directory, follow_symlinks=False)
          _check(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and _metadata(info) == snapshot[name], "file changed during cleanup")
          os.unlink(name, dir_fd=directory)
          remaining.remove(name)
        self._guard(owner, session)
        _check(os.path.samestat(os.fstat(directory), os.stat(segment, dir_fd=root, follow_symlinks=False)), "segment replaced")
        os.rmdir(segment, dir_fd=root)
