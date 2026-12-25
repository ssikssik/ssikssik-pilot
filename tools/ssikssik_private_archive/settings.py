"""Hardware enrollment and the local switch shared with the Rust web server."""
import fcntl
import hashlib
import os
import re
import secrets
import stat
from contextlib import contextmanager

from .device import Device, StateError, _directory, _READ


def _tag(owner):
  return "private-" + hashlib.sha256(b"ssikssik-archive-v1:" + owner.encode()).hexdigest()[:24]


def session_tag():
  # The switch pauses the worker, not manual transfers. The NAS separately
  # checks the combination of this tag and the session's dongle ID.
  try:
    return _tag(OwnerDevice().enrolled())
  except (OSError, ValueError):
    return None


def _read_switch(folder):
  try:
    fd = os.open("automatic", _READ, dir_fd=folder)
  except FileNotFoundError:
    # The original enrollment format has no switch and starts enabled.
    return True, None
  with os.fdopen(fd, "rb") as f:
    info = os.fstat(fd)
    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
      raise StateError("invalid switch")
    value = f.read(3)
    if value not in (b"0\n", b"1\n"):
      raise StateError("invalid switch")
    return value == b"1\n", (info.st_dev, info.st_ino, info.st_ctime_ns)


class OwnerDevice(Device):
  @property
  def config(self):
    return self.data / "ssikssik-private-archive"

  def enrolled(self):
    with _directory(self.config) as directory:
      fd = os.open("owner.sha256", os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory)
      try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
          raise StateError("invalid owner file")
        marker = os.read(fd, 66).removesuffix(b"\n")
      finally:
        os.close(fd)
    identity = self.identity()
    if marker != identity.encode():
      raise StateError("wrong owner")
    return identity

  def metadata(self):
    # Keep the archive in its own namespace without exposing the serial.
    params = self.data / "params/d"
    device_id = (params / "DongleId").read_text().strip()
    if device_id.lower() == "unregistereddevice" or not re.fullmatch(r"[A-Za-z0-9_-]{8,64}", device_id):
      raise StateError("missing device registration")
    return {"dongleId": device_id, "carName": _tag(self.identity())}

  @contextmanager
  def cleanup_lock(self):
    # Only the final local unlinks hold this lock, never hashing or HTTP.
    with _directory(self.config) as folder:
      fcntl.flock(folder, fcntl.LOCK_SH)
      yield

  def session(self, owner):
    if self.enrolled() != owner:
      raise StateError("owner changed")
    with _directory(self.config) as folder:
      enabled, generation = _read_switch(folder)
    if not enabled:
      raise StateError("automatic transfer paused")
    # Even a quick off/on cycle invalidates an in-flight deletion.
    return f"{super().session(owner)}:{generation}"

  def automatic(self):
    try:
      with _directory(self.config) as folder:
        fcntl.flock(folder, fcntl.LOCK_SH)
        self.enrolled()
        return _read_switch(folder)[0]
    except (OSError, ValueError):
      return None

  def set_automatic(self, enabled):
    if type(enabled) is not bool:
      raise StateError("expected a boolean")
    with _directory(self.config) as folder:
      fcntl.flock(folder, fcntl.LOCK_EX)
      self.enrolled()
      if _read_switch(folder)[0] == enabled:
        return enabled
      pending = ".automatic-" + secrets.token_hex(16)
      fd = os.open(pending, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600, dir_fd=folder)
      try:
        with os.fdopen(fd, "wb") as output:
          output.write(b"1\n" if enabled else b"0\n")
          output.flush()
          os.fsync(output.fileno())
        self.enrolled()
        os.rename(pending, "automatic", src_dir_fd=folder, dst_dir_fd=folder)
        os.fsync(folder)
      finally:
        try:
          os.unlink(pending, dir_fd=folder)
        except FileNotFoundError:
          pass
      return _read_switch(folder)[0]
