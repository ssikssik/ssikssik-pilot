"""Jetson side of a parked USB update. No network interface or listening socket."""
import base64
import hashlib
import http.client
import io
import os
from pathlib import Path
import re
import select
import shutil
import signal
import sys
import ssl
import stat
import subprocess
import tempfile
import time

ROOT = Path("/opt/jetlink")
HOST = "raw.githubusercontent.com"
PATH = "/ssikssik/ssikssik-jetson/main/install-n16.sh"
PREFIX = "0.10.4-ssikssik-0."
BRIDGE = "0.10.4-ssikssik-n16.5"
MAX_BYTES = 64 << 20


def revision(version):
  if version == BRIDGE:
    return (4, 0, "")
  match = re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+-ssikssik-0\.([1-9][0-9]{0,5})(?:\.([1-9][0-9]{0,5})([a-z]?))?", version)
  if not match or int(match[1]) < 5:
    raise ValueError("unsupported release")
  return (int(match[1]), int(match[2] or 0), match[3] or "")


def receive(prefix):
  line = input()
  if not line.startswith(prefix):
    raise ValueError("unexpected update step")
  return line[len(prefix):]


def send(line):
  print(line, flush=True)


def trusted_release(trt11=False):
  # Only the TLS ciphertext crosses USB. The Jetson authenticates GitHub and
  # chooses the repository/path. Neither a peer-supplied hash nor a URL is trusted.
  incoming, outgoing = ssl.MemoryBIO(), ssl.MemoryBIO()
  tls = ssl.create_default_context().wrap_bio(incoming, outgoing, server_hostname=HOST)
  def read_more():
    send("tls " + base64.b64encode(outgoing.read()).decode())
    block = base64.b64decode(receive("tls "), validate=True)
    if block:
      incoming.write(block)
    else:
      incoming.write_eof()

  while True:
    try:
      tls.do_handshake()
      break
    except ssl.SSLWantReadError:
      read_more()
  tls.write(f"GET {PATH} HTTP/1.1\r\nHost: {HOST}\r\nConnection: close\r\n\r\n".encode())
  data = bytearray()
  while len(data) <= 65536:
    try:
      block = tls.read(16384)
      if not block:
        break
      data.extend(block)
    except ssl.SSLWantReadError:
      read_more()
    except ssl.SSLEOFError:
      break
  else:
    raise ValueError("oversized release metadata")

  class Response:
    def makefile(self, mode):
      return io.BytesIO(data)
  response = http.client.HTTPResponse(Response())
  response.begin()
  if response.status != 200 or (response.length is None and not response.chunked):
    raise ValueError("missing release metadata")
  text = response.read().decode()
  return parse_release(text, trt11)


def parse_release(text, trt11=False):
  if trt11:
    version, = re.findall(r"^readonly trt11_version=(\S+)$", text, re.M)
    digest, = re.findall(r"^readonly trt11_sha256=([0-9a-f]{64})$", text, re.M)
    if revision(version) < (9, 4, "d") or digest == "0" * 64:
      raise ValueError("no TensorRT 11 release")
    return version, digest

  # New-prefix releases use next_prefix_* so pre-0.9.4 receivers keep reading latest_version.
  if re.search(r"^readonly next_prefix_(?:version|sha256)=", text, re.M):
    version, = re.findall(r"^readonly next_prefix_version=(\S+)$", text, re.M)
    digest, = re.findall(r"^readonly next_prefix_sha256=([0-9a-f]{64})$", text, re.M)
    revision(version)
    return version, digest
  # Keep the old version/sha256 pair frozen for receivers before 0.9.
  # Keep latest_* numeric for 0.9/0.9.1. A future letter release uses its own pair.
  if re.search(r"^readonly letter_(?:version|sha256)=", text, re.M):
    version, = re.findall(r"^readonly letter_version=(\S+)$", text, re.M)
    digest, = re.findall(r"^readonly letter_sha256=([0-9a-f]{64})$", text, re.M)
    if revision(version) <= revision(PREFIX + "9.2"):
      raise ValueError("old release")
    return version, digest
  version, = re.findall(r"^readonly latest_version=(\S+)$", text, re.M)
  digest, = re.findall(r"^readonly latest_sha256=([0-9a-f]{64})$", text, re.M)
  revision(version)
  return version, digest


def stage(folder, version, digest, trt11=False):
  flavor = "linux-aarch64-trt11" if trt11 else "linux-aarch64"
  archive = f"jetlink-server-{version}-{flavor}.tar.gz"
  sha = hashlib.sha256()
  with (folder / archive).open("xb") as out:
    while True:
      send("next")
      chunk = receive("data ")
      if not chunk:
        break
      block = base64.b64decode(chunk, validate=True)
      if not block or out.tell() + len(block) > MAX_BYTES:
        raise ValueError("bad release size")
      out.write(block)
      sha.update(block)
  if sha.hexdigest() != digest:
    raise ValueError("release checksum mismatch")
  (folder / (archive + ".sha256")).write_text(f"{digest}  {archive}\n")
  # Only run our locally installed installer. Substitute two validated literals.
  script = (ROOT / "current/bin/usb-install.sh").read_text()
  version_key, digest_key = ("readonly trt11_version", "readonly trt11_sha256") if trt11 else ("version", "sha256")
  script, n = re.subn(rf"^{version_key}=\S+$", f"{version_key}={version}", script, flags=re.M)
  script, m = re.subn(rf"^{digest_key}=[a-f0-9]{{64}}$", f"{digest_key}={digest}", script, flags=re.M)
  if n != 1 or m != 1:
    raise ValueError("invalid local installer")
  (folder / "install.sh").write_text(script)


def queue(folder):
  # Independent of jetlink-server.service so its restart cannot kill rollback.
  if folder.parent != ROOT or not folder.name.startswith(".usb-update-"):
    raise ValueError("unexpected staging path")
  subprocess.run(["/usr/bin/systemd-run", "--quiet", "--collect", "--unit=ssikssik-jetlink-update",
                  "--property=RuntimeMaxSec=180", "--property=UMask=0077",
                  "--working-directory=" + str(folder), "/bin/bash", "-c",
                  'trap \'rm -rf -- "$1"\' EXIT; bash ./install.sh --parked --offline .', "usb-update", str(folder)],
                 check=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, timeout=5)


NOO_REQUEST = "noo-v8-3"
NOO_LEASE = 8
NOO_LIMIT = 2300
# Commas before 0.9.4b accept only a bare "pending", so progress is sent on request.
NOO_POLLS = {b"poll noo-v8-3\n": "plain", b"poll noo-v8-3 progress\n": "progress"}
NOO_PROGRESS = re.compile(rb"(?:download|build|check) (?:[0-9]{1,3}|1000)")


def poll_noo():
  """The kind of poll received, or None once the lease is over."""
  # One request, one reply. A partial packet must not extend the parked lease.
  end = time.monotonic() + NOO_LEASE
  line = bytearray()
  while bytes(line) not in NOO_POLLS:
    remaining = end - time.monotonic()
    if remaining <= 0 or not select.select([sys.stdin], [], [], remaining)[0]:
      return None
    data = os.read(sys.stdin.fileno(), max(map(len, NOO_POLLS)) - len(line))
    if not data:
      return None
    line.extend(data)
    if not any(expected.startswith(line) for expected in NOO_POLLS):
      return None
  return NOO_POLLS[bytes(line)]


class NooProgress:
  """The helper's latest "stage permille" line, read without ever waiting for it."""
  def __init__(self, fd):
    os.set_blocking(fd, False)
    self.fd = fd
    self.buffer = b""
    self.latest = ""

  def reply(self, poll):
    try:
      while data := os.read(self.fd, 4096):
        *lines, self.buffer = (self.buffer + data)[-8192:].split(b"\n")
        for line in lines:
          if NOO_PROGRESS.fullmatch(line):
            self.latest = " " + line.decode()
    except BlockingIOError:
      pass
    return "pending" + (self.latest if poll == "progress" else "")


def maintain_noo(current):
  # Only the authenticated server bundle supplies code, URLs and artifact hashes.
  # Do not accept a package, a path, an arbitrary revision or a shell command over USB.
  if revision(current)[0] != 9:
    send("deferred")
    return
  folder = (ROOT / "current").resolve(strict=True)
  if folder != ROOT / current:
    send("fallback")
    return
  script = folder / "bin/noo-v8/auto-helper.sh"
  # Require a second offroad check before doing any work. EOF also cancels on
  # a new HELLO, when the Swift USB session closes the updater's input pipe.
  send("pending")
  poll = poll_noo()
  if not poll:
    return
  deadline = time.monotonic() + NOO_LIMIT
  source, sink = os.pipe()
  try:
    progress = NooProgress(source)
    child = subprocess.Popen(["/bin/bash", script, "--parked"], stdin=subprocess.DEVNULL,
                             stdout=sys.stderr, stderr=sys.stderr, pass_fds=(sink,),
                             env=dict(os.environ, SSIKSSIK_NOO_PROGRESS_FD=str(sink)))
  except BaseException:
    os.close(source)
    raise
  finally:
    os.close(sink)
  with os.fdopen(source, "rb", buffering=0), child as proc:
    try:
      while True:
        if time.monotonic() >= deadline:
          send("deferred")
          return
        result = proc.poll()
        if result is not None:
          send({0: "ready", 75: "deferred"}.get(result, "fallback"))
          return
        send(progress.reply(poll))
        poll = poll_noo()
        if not poll:
          return
    finally:
      if proc.poll() is None:
        proc.terminate()
        try:
          proc.wait(timeout=25)
        except subprocess.TimeoutExpired:
          proc.kill()


SC7_HELPER = Path("/usr/local/lib/ssikssik-sc7/approve.py")


def approve_sc7():
  # The separately paired, host-only installation owns this optional helper.
  for path in (*SC7_HELPER.parents, SC7_HELPER):
    info = path.lstat()
    kind = stat.S_ISREG if path == SC7_HELPER else stat.S_ISDIR
    if not kind(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
      raise ValueError("unsafe SC7 helper")
  os.execv("/usr/bin/python3", ["/usr/bin/python3", "-I", "-u", str(SC7_HELPER)])


# The comma may only read the state, ask for this one fixed upgrade, or carry its downloads.
JETPACK_REQUESTS = {"jetpack-status-1": "status", "jetpack-7.2.2-1": "start",
                    "jetpack-status-2": "status-usb", "jetpack-7.2.2-2": "start-usb", "jetpack-net-1": "net"}


def jetpack(action):
  helper = (ROOT / "current").resolve(strict=True) / "bin/ssikssik_jetpack.py"
  os.execv("/usr/bin/python3", ["/usr/bin/python3", "-I", "-B", "-u", str(helper), action])


def main():
  os.umask(0o077)
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
  current = (ROOT / "current/VERSION").read_text().strip()
  wanted = receive("start ")
  if wanted == "ssikssik-sc7-v1":
    return approve_sc7()
  if wanted in JETPACK_REQUESTS:
    return jetpack(JETPACK_REQUESTS[wanted])
  if wanted == NOO_REQUEST:
    maintain_noo(current)
    return
  if revision(wanted) <= revision(current):
    raise ValueError("not an upgrade")
  trt11 = (ROOT / "current/bin/jetpack-7.2.2").is_file()
  version, digest = trusted_release(trt11)
  if wanted != version or shutil.disk_usage(ROOT).free < 512 << 20:
    raise ValueError("release or storage unavailable")
  folder = Path(tempfile.mkdtemp(prefix=".usb-update-", dir=ROOT))
  queued = False
  try:
    stage(folder, version, digest, trt11)
    send("verified")
    if receive("apply ") != version or (ROOT / "current/VERSION").read_text().strip() != current:
      raise ValueError("stale update")
    queue(folder)
    queued = True
    send("queued")
  finally:
    if not queued:
      shutil.rmtree(folder, ignore_errors=True)


if __name__ == "__main__":
  main()
