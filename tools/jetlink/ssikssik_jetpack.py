"""Jetson side of the comma's JetPack 7.2.2 button.

The comma can only ask for this one fixed upgrade and read its state. Packages
come from the apt sources already configured on the Jetson, and the matching
server from the same authenticated release metadata as install-n16.sh.

When the Jetson's own connection cannot reach those servers, the same downloads
go through the comma: a local proxy hands their bytes to the parked USB update
channel. There is no USB network interface. The comma decides which servers it
connects to, and apt signatures and TLS are still checked here.

A dedicated systemd unit owns the work, so neither USB nor a server restart can
interrupt dpkg. The phase is on disk: after a power loss the unit continues.
"""
import base64
import contextlib
import fcntl
import hashlib
import http.client
import json
import os
from pathlib import Path
import re
import shutil
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.request

SOURCE_L4T = "39.2.1"
TARGET_L4T = "39.2.2"
TENSORRT = "11.4.1.31"
TRT_PACKAGES = ("libnvinfer11", "libnvinfer-plugin11", "libnvonnxparsers11")
# JetPack 7.2.1's TensorRT. The upgrade installs 11 beside it and removes nothing.
OLD_TRT_PACKAGES = ("libnvinfer10", "libnvinfer-plugin10", "libnvinfer-vc-plugin10", "libnvinfer-dispatch10",
                    "libnvinfer-lean10", "libnvonnxparsers10")
# Named only when installed. Otherwise apt may drop them instead of upgrading.
JETPACK_PACKAGES = ("nvidia-jetpack", "nvidia-jetpack-runtime", "nvidia-jetpack-dev")
INSTALLER = "https://raw.githubusercontent.com/ssikssik/ssikssik-jetson/main/install-n16.sh"
RELEASES = "https://github.com/ssikssik/ssikssik-jetson/releases/download"
# Everything the upgrade needs. The comma has the same list.
PROBES = (INSTALLER, "https://repo.download.nvidia.com/jetson/common/dists/r39.2/InRelease",
          "http://ports.ubuntu.com/ubuntu-ports/dists/noble/InRelease")
APT_HOSTS = ("repo.download.nvidia.com", "ports.ubuntu.com")
STATE_DIR = Path("/var/lib/ssikssik-jetpack")
RUN_DIR = Path("/run/ssikssik-jetpack")
UNIT = "ssikssik-jetpack.service"
UNIT_PATH = Path("/etc/systemd/system") / UNIT
AWAKE_LOCK = Path("/run/jetlink-awake.lock")
BOARD = Path("/etc/nv_boot_control.conf")
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
SERVER_UNIT = "jetlink-server.service"
# Every phase before "install" leaves the installed system untouched.
ACTIVE = ("check", "confirm", "download", "ready", "install", "reboot", "finish")
LEASE = 15
USB_WAIT = 60
CONFIRM_WAIT = 600
AWAY_WAIT = 600
USB_ATTEMPTS = 5
USB_LOSSES = 30
RESERVE = 2 << 30
MAX_SERVER = 64 << 20
APT_ENV = {"PATH": "/usr/sbin:/usr/bin:/sbin:/bin", "LC_ALL": "C.UTF-8", "HOME": "/root", "DEBIAN_FRONTEND": "noninteractive",
           # Restarting jetlink-server here would load half of the new driver.
           "NEEDRESTART_SUSPEND": "1", "NEEDRESTART_MODE": "l"}
# A plan that removes anything stops before it starts.
APT = ("apt-get", "-y", "--no-remove", "-o", "DPkg::Lock::Timeout=600", "-o", "Dpkg::Options::=--force-confdef",
       "-o", "Dpkg::Options::=--force-confold")
UNIT_TEXT = f"""[Unit]
Description=JetPack {TARGET_L4T} upgrade requested on the comma
After=local-fs.target {SERVER_UNIT} nvpmodel.service

[Service]
Type=exec
ExecStart=/usr/bin/python3 -I -B -u {STATE_DIR}/ssikssik_jetpack.py run
KillMode=mixed
TimeoutStopSec=45min
Nice=10
UMask=0022

[Install]
WantedBy=multi-user.target
"""


class Stop(Exception):
  """A reason the comma can show. Never carries a path, URL or package name."""


def log(message):
  print(message, file=sys.stderr, flush=True)


def write(path, text):
  path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
  tmp = path.with_name(f".{path.name}.tmp")
  with tmp.open("w") as out:
    out.write(text)
    out.flush()
    os.fsync(out.fileno())
  os.replace(tmp, path)
  folder = os.open(path.parent, os.O_RDONLY)
  try:
    os.fsync(folder)
  finally:
    os.close(folder)


def load():
  try:
    state = json.loads((STATE_DIR / "state.json").read_text())
    return state if isinstance(state, dict) else {}
  except (OSError, ValueError):
    return {}


def save(phase, **extra):
  write(STATE_DIR / "state.json", json.dumps({"phase": phase, **extra}))
  progress(0)
  log(f"phase: {phase} {extra or ''}")


def progress(permille):
  RUN_DIR.mkdir(mode=0o700, exist_ok=True)
  (RUN_DIR / "progress").write_text(str(permille))


def package_version(name):
  result = subprocess.run(["dpkg-query", "-W", "-f=${db:Status-Status} ${Version}", name], capture_output=True, text=True, timeout=20)
  status, _, version = result.stdout.partition(" ")
  return version if result.returncode == 0 and status == "installed" else ""


def status(usb=False):
  """`jetpack <L4T> <phase> <permille> <reason>`, for the comma.

  A comma that can share its connection also gets `<usb|-> <MB to download>`.
  """
  state = load()
  phase = state.get("phase", "idle")
  try:
    done = min(1000, max(0, int((RUN_DIR / "progress").read_text())))
  except (OSError, ValueError):
    done = 0
  l4t = re.match(r"[0-9]+(?:\.[0-9]+){2}", package_version("nvidia-l4t-core"))
  if phase == "confirm" and not usb:
    phase = "download"
  line = f"jetpack {l4t[0] if l4t else '-'} {phase} {done} {state.get('error') or '-'}"
  if usb:
    wanted = phase in ACTIVE and (RUN_DIR / "usb-wanted").exists()
    line += f" {'usb' if wanted else '-'} {int(state.get('mb') or 0)}"
  return line


def touch_lease():
  RUN_DIR.mkdir(mode=0o700, exist_ok=True)
  (RUN_DIR / "parked").write_text(str(time.monotonic()))


def begin():
  """Install the unit and return. A second request never restarts the work."""
  touch_lease()
  if load().get("phase") in ACTIVE and unit_active():
    return
  # The server directory can change during the upgrade. Run a private copy.
  write(STATE_DIR / "ssikssik_jetpack.py", Path(__file__).read_text())
  save("check")
  UNIT_PATH.write_text(UNIT_TEXT)
  for args in (("daemon-reload",), ("enable", UNIT), ("start", "--no-block", UNIT)):
    subprocess.run(["systemctl", *args], check=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, timeout=30)


def unit_active(unit=UNIT):
  return subprocess.run(["systemctl", "is-active", "--quiet", unit], timeout=20).returncode == 0


def parked():
  """The comma polls only in Park. Without a server no car can be using us."""
  try:
    if 0 <= time.monotonic() - float((RUN_DIR / "parked").read_text()) < LEASE:
      return True
  except (OSError, ValueError):
    pass
  return not unit_active(SERVER_UNIT)


@contextlib.contextmanager
def awake():
  """The same lock that keeps Jetlink from suspending a busy Jetson."""
  with open(os.open(AWAKE_LOCK, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o644), "r+") as lock:
    fcntl.flock(lock, fcntl.LOCK_SH)
    yield


def wait_parked():
  while not parked():
    time.sleep(2)


def hold(ready, limit, reason):
  """Wait for the parked comma. A long absence ends the attempt: we stay awake for it."""
  here = away = 0
  while not ready():
    if parked():
      here += 1
    else:
      away += 1
    if here > limit or away > AWAY_WAIT:
      raise Stop(reason)
    time.sleep(1)


FRAME = struct.Struct(">HBH")  # stream, kind, length
OPEN, DATA, CLOSE, OPENED = 1, 2, 3, 4
EXCHANGE = 65536
BLOCK = EXCHANGE // 4 - FRAME.size


def frames(blob):
  while blob:
    stream, kind, length = FRAME.unpack_from(blob)
    data = blob[FRAME.size:FRAME.size + length]
    if len(data) != length:
      raise ValueError("short frame")
    yield stream, kind, data
    blob = blob[FRAME.size + length:]


def read_exact(conn, count):
  data = b""
  while len(data) < count:
    block = conn.recv(count - len(data))
    if not block:
      raise EOFError
    data += block
  return data


class Client:
  def __init__(self, sock):
    self.sock = sock
    self.opened = threading.Event()
    self.failed = False


class Relay:
  """A proxy on loopback whose connections are made by the comma.

  The USB helper connects to `usb.sock` and trades one blob of frames for
  another, so a client that reads slowly also slows the comma down.
  """
  def __init__(self):
    self.lock = threading.Condition()
    self.clients = {}
    self.outgoing = bytearray()
    self.next_id = 0
    self.usb = None
    self.proxy = socket.create_server(("127.0.0.1", 0))
    self.port = self.proxy.getsockname()[1]
    RUN_DIR.mkdir(mode=0o700, exist_ok=True)
    path = RUN_DIR / "usb.sock"
    path.unlink(missing_ok=True)
    self.listener = socket.socket(socket.AF_UNIX)
    self.listener.bind(str(path))
    self.listener.listen()
    for accept in (self.accept_usb, self.accept_clients):
      threading.Thread(target=accept, daemon=True).start()

  def connected(self):
    return self.usb is not None

  def accept_usb(self):
    while True:
      conn, _ = self.listener.accept()
      with self.lock:
        previous, self.usb = self.usb, conn
        self.reset()
      if previous:
        with contextlib.suppress(OSError):
          previous.shutdown(socket.SHUT_RDWR)
      threading.Thread(target=self.serve_usb, args=(conn,), daemon=True).start()

  def reset(self):
    for client in self.clients.values():
      self.end(client)
    self.clients.clear()
    self.outgoing.clear()
    self.lock.notify_all()

  @staticmethod
  def end(client):
    client.failed = True
    client.opened.set()
    with contextlib.suppress(OSError):
      client.sock.shutdown(socket.SHUT_RDWR)

  def serve_usb(self, conn):
    try:
      while True:
        size, = struct.unpack(">I", read_exact(conn, 4))
        if size > EXCHANGE:
          raise ValueError("oversized blob")
        reply = self.exchange(read_exact(conn, size))
        conn.sendall(struct.pack(">I", len(reply)) + reply)
    except (OSError, EOFError, ValueError, struct.error) as error:
      log(f"comma connection ended: {error!r}")
    finally:
      conn.close()
      with self.lock:
        if self.usb is conn:
          self.usb = None
          self.reset()

  def exchange(self, blob):
    for stream, kind, data in frames(blob):
      with self.lock:
        client = self.clients.get(stream)
      if client is None:
        continue
      if kind == OPENED:
        client.opened.set()
      elif kind == DATA:
        try:
          client.sock.sendall(data)
        except OSError:
          self.drop(stream)
      elif kind == CLOSE:
        with self.lock:
          self.clients.pop(stream, None)
        self.end(client)
    with self.lock:
      # Frames are queued whole. Never cut one.
      size = 0
      while size < len(self.outgoing):
        end = size + FRAME.size + FRAME.unpack_from(self.outgoing, size)[2]
        if end > EXCHANGE:
          break
        size = end
      reply = bytes(self.outgoing[:size])
      del self.outgoing[:size]
      self.lock.notify_all()
    return reply

  def queue(self, client, stream, kind, data=b""):
    with self.lock:
      self.lock.wait_for(lambda: self.clients.get(stream) is not client or len(self.outgoing) < 4 * EXCHANGE)
      if self.clients.get(stream) is not client:
        raise OSError("relay closed")
      self.outgoing += FRAME.pack(stream, kind, len(data)) + data

  def drop(self, stream):
    with self.lock:
      client = self.clients.pop(stream, None)
      if client:
        self.outgoing += FRAME.pack(stream, CLOSE, 0)
        self.end(client)

  def accept_clients(self):
    while True:
      sock, _ = self.proxy.accept()
      # The comma waits 6 s for each answer.
      sock.settimeout(4)
      threading.Thread(target=self.serve_client, args=(sock,), daemon=True).start()

  def serve_client(self, sock):
    stream = None
    client = Client(sock)
    try:
      head = b""
      while b"\r\n\r\n" not in head:
        block = sock.recv(BLOCK)
        if not block or len(head) > BLOCK:
          return
        head += block
      method, target = head.split(b" ", 2)[:2]
      tunnel = method == b"CONNECT"
      # apt sends "GET http://host/path" for plain HTTP. Origin servers accept that form.
      address = target if tunnel else target.split(b"/", 3)[2]
      if b":" not in address:
        address += b":80"
      with self.lock:
        if self.usb is None:
          raise OSError("no comma")
        while self.next_id in self.clients:
          self.next_id = (self.next_id + 1) % 65536
        stream, self.next_id = self.next_id, (self.next_id + 1) % 65536
        self.clients[stream] = client
      self.queue(client, stream, OPEN, address)
      if not client.opened.wait(30) or client.failed:
        raise OSError("not reachable from the comma")
      if tunnel:
        sock.sendall(b"HTTP/1.1 200 OK\r\n\r\n")
      else:
        for at in range(0, len(head), BLOCK):
          self.queue(client, stream, DATA, head[at:at + BLOCK])
      while True:
        try:
          data = sock.recv(BLOCK)
        except TimeoutError:
          continue
        if not data:
          return
        self.queue(client, stream, DATA, data)
    except (OSError, ValueError, IndexError) as error:
      log(f"comma relay: {error}")
    finally:
      if stream is not None:
        with self.lock:
          mine = self.clients.get(stream) is client
        if mine:
          self.drop(stream)
      sock.close()


def serve_net():
  """USB helper: one line from the comma, one answer, until either side stops."""
  end = time.monotonic() + 10
  while True:
    conn = socket.socket(socket.AF_UNIX)
    try:
      conn.connect(str(RUN_DIR / "usb.sock"))
      break
    except OSError:
      conn.close()
      if time.monotonic() > end:
        raise
      time.sleep(0.2)
  conn.settimeout(30)
  print(status(usb=True), flush=True)
  buffer = bytearray()
  while True:
    while b"\n" not in buffer:
      if not select.select([sys.stdin], [], [], LEASE)[0]:
        return
      block = os.read(sys.stdin.fileno(), 1 << 17)
      if not block:
        return
      buffer += block
    line, _, rest = bytes(buffer).partition(b"\n")
    buffer = bytearray(rest)
    touch_lease()
    if line == b"approve":
      (RUN_DIR / "approved").touch()
    if line in (b"approve", b"status"):
      print(status(usb=True), flush=True)
      continue
    if not line.startswith(b"net "):
      raise ValueError("unexpected request")
    blob = base64.b64decode(line[4:], validate=True)
    try:
      conn.sendall(struct.pack(">I", len(blob)) + blob)
      reply = read_exact(conn, struct.unpack(">I", read_exact(conn, 4))[0])
    except (OSError, EOFError):
      return  # The upgrade ended or restarted. The comma asks for the state again.
    print("net " + base64.b64encode(reply).decode(), flush=True)


class Network:
  """The Jetson's own connection first, then the comma's."""
  def __init__(self):
    self.relay = None

  def online(self, step, before=None):
    """`step(port)` raises Stop("network") to be tried through the comma."""
    if self.relay is None:
      try:
        return step(None)
      except Stop as reason:
        if str(reason) != "network":
          raise
      log("using the comma's connection")
      (RUN_DIR / "approved").unlink(missing_ok=True)
      self.relay = Relay()
      (RUN_DIR / "usb-wanted").touch()
    failures = losses = 0
    while failures < USB_ATTEMPTS and losses < USB_LOSSES:
      hold(self.relay.connected, USB_WAIT, "network")
      if before:
        before()
      try:
        return step(self.relay.port)
      except Stop as reason:
        if str(reason) != "network":
          raise
        # Driving away is not a failure of the server.
        if self.relay.connected():
          failures += 1
        else:
          losses += 1
    raise Stop("network")

  @staticmethod
  def done():
    (RUN_DIR / "usb-wanted").unlink(missing_ok=True)


def capture(*args, timeout=600):
  return subprocess.run(args, env=APT_ENV, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=timeout)


def run_apt(args, kind, port=None):
  """Run apt and publish its own percentage. `kind` is dlstatus or pmstatus."""
  if port:
    proxies = (f"Acquire::{scheme}::Proxy::{host}=http://127.0.0.1:{port}" for scheme in ("http", "https") for host in APT_HOSTS)
    args = (args[0], *(part for proxy in proxies for part in ("-o", proxy)), *args[1:])
  source, sink = os.pipe()
  try:
    child = subprocess.Popen([args[0], "-o", f"APT::Status-Fd={sink}", *args[1:]], env=APT_ENV, stdin=subprocess.DEVNULL,
                             stdout=sys.stderr, stderr=sys.stderr, pass_fds=(sink,))
  finally:
    os.close(sink)
  with os.fdopen(source, errors="replace") as lines, child:
    for line in lines:
      field = line.split(":")
      if field[0] == kind and len(field) > 2:
        with contextlib.suppress(ValueError):
          progress(min(1000, max(0, int(float(field[2]) * 10))))
  return child.returncode == 0


def size(text):
  units = {"B": 1, "kB": 10**3, "MB": 10**6, "GB": 10**9}
  value, unit = text.split()
  return int(float(value.replace(",", "")) * units[unit])


def upgrade(*options, apt=APT):
  return (*apt, *options, "dist-upgrade", *TRT_PACKAGES, *(name for name in JETPACK_PACKAGES if package_version(name)))


def check_plan(text):
  """Accept only an upgrade to the exact releases our server was built for."""
  plan = dict(re.findall(r"^Inst (\S+) (?:\[[^\]]*\] )?\((\S+)", text, re.M))
  if re.search(r"^Remv ", text, re.M):
    log("refused, packages would be removed: " + " ".join(re.findall(r"^Remv (\S+)", text, re.M)))
    raise Stop("plan")
  for name, wanted in (("nvidia-l4t-core", TARGET_L4T + "-"), *((name, TENSORRT + "-") for name in TRT_PACKAGES)):
    version = plan.get(name) or package_version(name)
    if not version.startswith(wanted):
      log(f"refused, {name} would be {version or 'missing'}")
      raise Stop("version")


def download_size(text):
  need = re.search(r"^Need to get (?:([\d.,]+ [kMG]?B)/)?([\d.,]+ [kMG]?B) of archives", text, re.M)
  return size(need[1] or need[2]) if need else 0


def needed_space(text):
  extra = re.search(r"^After this operation, ([\d.,]+ [kMG]?B) of additional disk space", text, re.M)
  return download_size(text) + (size(extra[1]) if extra else 0) + RESERVE


def summary():
  # An "Assume-Yes" in apt.conf beats --assume-no, so switch it off too.
  return capture(*upgrade("-o", "APT::Get::Assume-Yes=false", "--assume-no", "--download-only", apt=("apt-get",))).stdout


def update_lists(port):
  # apt only warns about unreachable servers. Tell "no internet" from "no such release".
  for url in PROBES:
    fetch(url, 1 << 20, port)
  if not run_apt(("apt-get", "-o", "DPkg::Lock::Timeout=600", "-o", "Acquire::Retries=3", "update"), "dlstatus", port):
    raise Stop("network")


def confirm_data():
  """The comma answers at once on Wi-Fi. On cellular its user has to agree."""
  need = download_size(summary())
  (RUN_DIR / "approved").unlink(missing_ok=True)
  save("confirm", mb=need // 10**6 + MAX_SERVER // 10**6)
  hold((RUN_DIR / "approved").exists, CONFIRM_WAIT, "data")
  save("download")


def download(port):
  download_server(port)
  if not run_apt(upgrade("-o", "Acquire::Retries=3", "--download-only"), "dlstatus", port):
    raise Stop("network")


def check(network):
  if os.uname().machine != "aarch64" or not re.search(r"^TNSPEC\s.*3767-", BOARD.read_text() if BOARD.is_file() else "", re.M):
    raise Stop("board")
  if not package_version("nvidia-l4t-core").startswith((SOURCE_L4T + "-", TARGET_L4T + "-")):
    raise Stop("version")
  # Finish anything an earlier interruption left behind before planning.
  if capture("dpkg", "--audit").stdout.strip() and capture("dpkg", "--configure", "-a", timeout=1800).returncode:
    raise Stop("packages")
  network.online(update_lists)
  plan = capture(*upgrade("-s"))
  # A refused removal is an error too. Ask again without the guard for the log.
  if plan.returncode:
    detail = capture(*upgrade("-s", apt=("apt-get",)))
    log(plan.stderr.strip())
    check_plan(detail.stdout)
    raise Stop("plan")
  check_plan(plan.stdout)
  if shutil.disk_usage("/").free < needed_space(summary()):
    raise Stop("space")


def fetch(url, limit, port=None):
  proxy = f"http://127.0.0.1:{port}"
  opener = urllib.request.build_opener(urllib.request.ProxyHandler({"http": proxy, "https": proxy} if port else {}))
  request = urllib.request.Request(url, headers={"User-Agent": "ssikssik-jetpack"})
  try:
    with opener.open(request, timeout=30 if port else 10) as response:
      if url.startswith("https://") and not response.url.startswith("https://"):
        raise Stop("network")
      data = bytearray()
      while block := response.read(1 << 20):
        data += block
        if len(data) > limit:
          raise Stop("server")
      if response.length:
        raise http.client.IncompleteRead(bytes(data), response.length)
      return bytes(data)
  except (OSError, http.client.HTTPException) as error:
    log(f"download failed: {url.split('/')[2]}: {error}")
    raise Stop("network") from error


def download_server(port=None):
  """Keep the matching server ready: the network may be gone after the reboot."""
  script = fetch(INSTALLER, 1 << 20, port)
  text = script.decode()
  version = re.findall(r"^readonly trt11_version=([0-9.]+-ssikssik-0\.[0-9.]+[a-z]?)$", text, re.M)
  digest = re.findall(r"^readonly trt11_sha256=([0-9a-f]{64})$", text, re.M)
  if len(version) != 1 or len(digest) != 1:
    raise Stop("server")
  name = f"jetlink-server-{version[0]}-linux-aarch64-trt11.tar.gz"
  bundle = fetch(f"{RELEASES}/v{version[0]}/{name}", MAX_SERVER, port)
  if hashlib.sha256(bundle).hexdigest() != digest[0]:
    raise Stop("server")
  folder = STATE_DIR / "server"
  shutil.rmtree(folder, ignore_errors=True)
  folder.mkdir(mode=0o700, parents=True)
  (folder / name).write_bytes(bundle)
  (folder / f"{name}.sha256").write_text(f"{digest[0]}  {name}\n")
  (folder / "install-n16.sh").write_bytes(script)
  os.sync()


def install():
  # Shutting down waits for dpkg instead of killing it. Children inherit this.
  previous = signal.signal(signal.SIGTERM, signal.SIG_IGN)
  try:
    install_packages()
  finally:
    signal.signal(signal.SIGTERM, previous)


def install_packages():
  for attempt in range(3):
    if attempt:
      log("retrying the package installation")
      capture("dpkg", "--force-confdef", "--force-confold", "--configure", "-a", timeout=3600)
      run_apt((*APT, "-f", "install"), "pmstatus")
    if run_apt(upgrade(), "pmstatus") and not capture("dpkg", "--audit").stdout.strip():
      if package_version("nvidia-l4t-core").startswith(TARGET_L4T + "-") and \
         all(package_version(name).startswith(TENSORRT + "-") for name in TRT_PACKAGES):
        return
  raise Stop("install")


def finish():
  """After the reboot. The installer restores the previous server if it fails."""
  folder = STATE_DIR / "server"
  for attempt in range(3):
    if attempt:
      time.sleep(30)
    if subprocess.run(["/bin/bash", folder / "install-n16.sh", "--parked", "--offline", folder], env=APT_ENV,
                      stdin=subprocess.DEVNULL, stdout=sys.stderr, stderr=sys.stderr, timeout=600).returncode == 0:
      return
  raise Stop("server")


def close(phase, **extra):
  Network.done()
  save(phase, **extra)
  subprocess.run(["systemctl", "disable", UNIT], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
  if phase == "done":
    shutil.rmtree(STATE_DIR / "server", ignore_errors=True)
    capture("apt-get", "clean")


def run():
  state = load()
  phase = state.get("phase")
  if phase not in ACTIVE:
    return
  Network.done()
  boot = BOOT_ID.read_text().strip()
  try:
    if phase in ("reboot", "finish"):
      if phase == "reboot" and state.get("boot") == boot:
        wait_parked()
        subprocess.run(["systemctl", "reboot"], check=True)
        return
      with awake():
        save("finish")
        finish()
      close("done")
      return
    if phase == "install":
      # Half-installed packages cannot wait for a comma.
      with awake():
        install()
    else:
      with awake():
        save("check")
        network = Network()
        check(network)
        save("download")
        network.online(download, before=confirm_data)
        network.done()
      save("ready")
      wait_parked()
      with awake():
        save("install")
        install()
    save("reboot", boot=boot)
    os.sync()
    # Let the comma read the phase once before the link drops.
    time.sleep(6)
    wait_parked()
    subprocess.run(["systemctl", "reboot"], check=True)
  except Stop as reason:
    close("failed", error=str(reason))
  except Exception as error:
    log(f"unexpected: {error!r}")
    close("failed", error="install" if load().get("phase") == "install" else "internal")


def engine_ready(cache):
  """The engine loaded last was built by TensorRT 11, so nothing needs 10 any more."""
  try:
    sha = json.loads((cache / "last-loaded.json").read_text())["sha256"]
  except (OSError, ValueError, KeyError, TypeError):
    return False
  if not isinstance(sha, str) or not re.fullmatch(r"[0-9a-f]{64}", sha):
    return False
  major = TENSORRT.split(".")[0]
  return any(plan.with_name(plan.name.removesuffix(".plan") + ".json").is_file()
             for plan in (cache / "engines").glob(f"{sha[:16]}.trt{major}.*.plan"))


def clean(cache):
  """Remove TensorRT 10 when the server starts, once TensorRT 11 has proven itself."""
  if load().get("phase") in ACTIVE or not package_version("nvidia-l4t-core").startswith(TARGET_L4T + "-") or \
     not all(package_version(name).startswith(TENSORRT + "-") for name in TRT_PACKAGES):
    return
  # A power loss can leave a package half removed. Finish that too.
  states = dict(line.split() for line in capture("dpkg-query", "-W", "-f=${Package} ${db:Status-Status}\n", *OLD_TRT_PACKAGES).stdout.splitlines())
  old = [name for name in OLD_TRT_PACKAGES if states.get(name, "not-installed") not in ("not-installed", "config-files")]
  if not old:
    return
  if not engine_ready(cache):
    log("keeping TensorRT 10 until a TensorRT 11 engine has been loaded")
    return
  remove = ("apt-get", "-y", "-o", "DPkg::Lock::Timeout=600", "-o", "APT::Get::AutomaticRemove=false", "remove", *old)
  plan = capture(*remove[:1], "-s", *remove[1:])
  removed = set(re.findall(r"^(?:Remv|Purg) (\S+)", plan.stdout, re.M))
  if plan.returncode or removed != set(old) or re.search(r"^Inst ", plan.stdout, re.M):
    log("keeping TensorRT 10, other packages would change: " + " ".join(sorted(removed - set(old))))
    return
  # Shutting down waits for dpkg instead of killing it. Children inherit this.
  signal.signal(signal.SIGTERM, signal.SIG_IGN)
  before = shutil.disk_usage("/").free
  with awake():
    result = capture(*remove, timeout=None)
  if result.returncode:
    log("TensorRT 10 was not removed: " + result.stderr.strip())
    return
  log(f"removed TensorRT 10, {(shutil.disk_usage('/').free - before) // 10**6} MB freed")


if __name__ == "__main__":
  os.umask(0o022)
  if os.geteuid() == 0 and len(sys.argv) == 3 and sys.argv[1] == "clean":
    # Only the server itself runs this, never the comma.
    clean(Path(sys.argv[2]))
    sys.exit()
  action = sys.argv[1] if len(sys.argv) == 2 else ""
  if os.geteuid() != 0 or action not in ("run", "status", "start", "status-usb", "start-usb", "net"):
    sys.exit("usage: ssikssik_jetpack.py run|status|start|status-usb|start-usb|net (as root)")
  if action == "run":
    run()
  elif action == "net":
    touch_lease()
    serve_net()
  else:
    # The comma sends these only while it is parked.
    begin() if action.startswith("start") else touch_lease()
    print(status(usb=action.endswith("-usb")), flush=True)
