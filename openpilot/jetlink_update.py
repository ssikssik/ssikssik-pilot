"""Parked USB updates and their read-only status for the web model selector."""
import base64
import hashlib
import json
import re
import socket
import tempfile
import time
import urllib.request
from pathlib import Path

from jetlink import protocol as P
from jetlink.comma import gadget
from openpilot import jetlink_park as park
from openpilot.jetlink_adapter import USB_KEY

# n16.4 authenticates only n16.* releases. Keep its bridge immutable.
LEGACY = "0.10.4-ssikssik-n16.4"
BRIDGE = "0.10.4-ssikssik-n16.5"
BRIDGE_SHA256 = "ea72ded63bacb266cb8d4880cdb390f7c7017b919280c0af7d4bc55cadcdc220"
PREFIX = "0.10.4-ssikssik-0."
# Up to 0.8 the receiver authenticates only two-part versions. 0.9 is
# their final hop before the patch-capable metadata channel.
PATCH_BRIDGE = PREFIX + "9"
LETTER_BRIDGE = PATCH_BRIDGE + ".2"
PREFIX_BRIDGE = PATCH_BRIDGE + ".4"
TARGET = "0.11.2-ssikssik-0.9.8a"
# JetPack 7.2.2 gets the same version, built for TensorRT 11.
TRT11_TARGET = TARGET
TRT11_SHA256 = "77a00b65246c7f79ca53995e05aca5ee0a1bed9c0a0eb8ee70ade3fdf932cdb4"
NOO_MODEL = "noo-v8-3"
NOO_TIMEOUT = 2400.
PARK_RETRY = 600.
_park_check = 0.
# The first server that answers a progress poll. Older ones cancel on an unknown request.
NOO_PROGRESS_VERSION = "0.11.2-ssikssik-0.9.4b"
NOO_STAGES = {"download": "모델 다운로드", "build": "엔진 생성", "check": "추론 검사"}
PATCH_BRIDGE_SHA256 = "6a8f56b22bdef3682cf75e66575dc4968816d9bbc8ceedf3723dc43db595ad28"
LETTER_BRIDGE_SHA256 = "4fdd7f0e44fcc4a669f74bfd8c52d3b34ae7442107533ef87a04d4099ad14e0c"
PREFIX_BRIDGE_SHA256 = "544b879555f88d969b09a0dcce3c7e2980bc0edd0b4f30825fea1948c827f45c"
SHA256 = "6c8cc4ba9ab6e377828f1027d421979367c82a1921bc352eb25f0c204ae15f85"
HOST = "raw.githubusercontent.com"
ATTEMPT = Path("/dev/shm/ssikssik-jetlink-upgrade")
BLOCK = 64 << 10


def permitted(op, stopped):
  parked = (op.get("IsOffroad") is True and op.get("IsOnroad") is False) or park.in_park()
  return not stopped() and op.get(USB_KEY) is True and parked and gadget.pending_shutdown() is None


def _revision(version):
  if isinstance(version, str) and (match := re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+-ssikssik-0\.([1-9][0-9]{0,5})(?:\.([1-9][0-9]{0,5})([a-z]?))?", version)):
    return int(match[1]), int(match[2] or 0), match[3] or ""
  return None


def next_release(current, trt11=False):
  if trt11:
    revision = _revision(current)
    if revision and (9, 4, "c") <= revision < _revision(TRT11_TARGET):
      return TRT11_TARGET, TRT11_SHA256
    return None
  if current == LEGACY:
    return BRIDGE, BRIDGE_SHA256
  revision = _revision(current)
  if current == BRIDGE or (revision and (5, 0, "") <= revision < _revision(PATCH_BRIDGE)):
    return PATCH_BRIDGE, PATCH_BRIDGE_SHA256
  if revision and _revision(PATCH_BRIDGE) <= revision < _revision(TARGET):
    # These receivers only accept latest_version, which stays at PREFIX_BRIDGE.
    if not TARGET.startswith(PREFIX) and current.startswith(PREFIX) and revision < _revision(PREFIX_BRIDGE):
      return PREFIX_BRIDGE, PREFIX_BRIDGE_SHA256
    if _revision(TARGET)[2] and revision < _revision(LETTER_BRIDGE):
      return LETTER_BRIDGE, LETTER_BRIDGE_SHA256
    return TARGET, SHA256
  return None


def _version_path(op):
  return Path(op.model_root()) / "jetlink" / "server-version.json"


def _read_version(op):
  try:
    return gadget.read_record(_version_path(op)) or {}
  except ValueError:
    return {}


def _save_version(op, record):
  try:
    gadget.write_record(_version_path(op), record)
  except OSError:
    # Display-only bookkeeping must never interrupt a transfer or its restart.
    gadget.log.warning("jetlink: could not save the server version")


def _known_version(value):
  return _revision(value) is not None or (isinstance(value, str) and re.fullmatch(r"0\.10\.4-ssikssik-n16\.[1-9][0-9]{0,5}", value) is not None)


def trt11_peer(hello):
  runtime = hello.get("trt_version")
  return hello.get("device") == "Orin-sm87" and isinstance(runtime, str) and runtime.startswith("11.")


def observe_version(op, version, trt11=False):
  """Only a real provisioning HELLO can confirm an installation, including after a reboot."""
  old = _read_version(op)
  version = version if _known_version(version) else None
  automatic = bool(version and (old.get("queued") == version or
                                (old.get("version") == version and old.get("automatic") is True)))
  now = int(time.time())
  report = {"version": version, "checked": now, "automatic": automatic}
  if trt11:
    report["trt11"] = True
  # The old process can still answer just before systemd restarts the server.
  queued_at = old.get("queued_at")
  if (version and version == old.get("version") and _known_version(old.get("queued"))
      and type(queued_at) is int and 0 <= now - queued_at < 180):
    report.update(queued=old["queued"], queued_at=queued_at)
  _save_version(op, report)


def server_status(op):
  """Read the last USB report even while modeld owns the link. Never probe the host."""
  record = _read_version(op)
  trt11 = record.get("trt11") is True
  target = TRT11_TARGET if trt11 else TARGET
  version = record.get("version")
  checked = record.get("checked")
  if not _known_version(version) or type(checked) is not int or not 0 < checked < 10**11:
    return {"state": "unknown", "target": target}
  if version == target:
    state = "updated" if record.get("automatic") is True else "installed"
  elif release := next_release(version, trt11):
    state = "confirming" if record.get("queued") == release[0] else "pending"
  elif (revision := _revision(version)) and revision > _revision(target):
    state = "newer"
  else:
    state = "unsupported"
  return {"version": version, "checked": checked, "target": target, "state": state}


def download(dest, check, version, digest, trt11=False):
  flavor = "linux-aarch64-trt11" if trt11 else "linux-aarch64"
  url = f"https://github.com/ssikssik/ssikssik-jetson/releases/download/v{version}/jetlink-server-{version}-{flavor}.tar.gz"
  sha = hashlib.sha256()
  with urllib.request.urlopen(url, timeout=4) as response:
    if not response.geturl().startswith("https://"):
      raise ValueError("insecure release redirect")
    while True:
      check()
      chunk = response.read(BLOCK)
      if not chunk:
        break
      if dest.tell() + len(chunk) > 64 << 20:
        raise ValueError("oversized server release")
      sha.update(chunk)
      dest.write(chunk)
  if sha.hexdigest() != digest:
    raise ValueError("incorrect Jetlink release digest")
  dest.seek(0)


def transfer(source, exchange, progress, version):
  # The Jetson does TLS itself. Relay only to the fixed GitHub endpoint.
  reply = exchange("start " + version)
  if not reply.startswith("tls "):
    raise ValueError("receiver unavailable")
  with socket.create_connection((HOST, 443), timeout=3) as relay:
    for _ in range(64):
      if reply == "next":
        break
      if not reply.startswith("tls "):
        raise ValueError("release verification failed")
      relay.sendall(base64.b64decode(reply[4:], validate=True))
      data = relay.recv(16384)
      reply = exchange("tls " + base64.b64encode(data).decode())
    else:
      raise ValueError("release verification timed out")

  size = source.seek(0, 2)
  source.seek(0)
  while chunk := source.read(BLOCK):
    if exchange("data " + base64.b64encode(chunk).decode()) != "next":
      raise ValueError("server transfer interrupted")
    progress.report("upload", source.tell() / size, "젯링크 서버 전송 중")
  if exchange("data ") != "verified":
    raise ValueError("Jetson verification failed")
  if exchange("apply " + version) != "queued":
    raise ValueError("server restart not confirmed")


def _mark_attempt(value):
  with tempfile.NamedTemporaryFile(dir=ATTEMPT.parent, delete=False) as mark:
    mark.write(value.encode())
  Path(mark.name).replace(ATTEMPT)


def _exchange(client, line):
  # Update packets never carry inference frames. A normal hello renegotiates
  # model capabilities after a cancelled transfer or a server restart.
  seq = client._next_seq()
  fields = {"name": client.name, "nonce": client.nonce, "ssikssik_update": line}
  client.t.send_json(P.Msg.HELLO_REQ, seq, {"client": fields}, timeout=2.)
  msg = client._expect(P.Msg.HELLO_RESP, seq, 6.)
  return json.loads(bytes(msg.payload))["ssikssik_update"]


def _noo_progress(reply):
  """The label and fraction of "pending <stage> <permille>", or None."""
  if (match := re.fullmatch(r"pending (download|build|check) ([0-9]{1,4})", reply)) and int(match[2]) <= 1000:
    return NOO_STAGES[match[1]], int(match[2]) / 1000
  return None


def provision_noo(op, client, hello, stopped, progress, reconnect):
  """Maintain the parked lease for integrated engine preparation, then negotiate a fresh V3 session."""
  from jetlink.client import NOO_INTEGRATED_SHA, NOO_S2B_SHA, NooUnavailable
  from jetlink.spec import PARALLAX_SHA
  from openpilot.jetlink_models import selected_sha

  prefer_s2b = op.get("JetlinkOrinNooS2b") is True
  if prefer_s2b and hello.get("ssikssik_noo_v8_s2b_ready") == NOO_S2B_SHA:
    return reconnect()
  revision = _revision(hello.get("ssikssik_update_v1"))
  # 0.9 only understands noo-v8-2. If the server update was deferred,
  # reconnect without sending a new install command or changing the opt-in.
  if (not revision or revision[0] != 9 or revision[1] < 1 or client.name != "provision"
      or hello.get("protocol") != 3 or hello.get("backend") != "trt" or hello.get("device") != "Orin-sm87"):
    return reconnect()

  def check():
    if not (permitted(op, stopped) and gadget.host_attached() and op.get("JetlinkOrinNooV8") is True
            and selected_sha(op) == PARALLAX_SHA):
      # No more polls. The server cancels when the lease expires.
      raise InterruptedError("left the parked NOO v8 installation window")

  check()
  progress.report("waiting", 0., "NOO v8 통합 모델 확인 중")
  started = time.monotonic()
  deadline = started + NOO_TIMEOUT
  command = "start " + NOO_MODEL
  detailed = revision >= _revision(NOO_PROGRESS_VERSION)
  while True:
    check()
    if time.monotonic() >= deadline:
      result = "timeout"
      break
    result = _exchange(client, command)
    check()
    if result == "pending":
      if command.startswith("start "):
        progress.report("waiting", 0., "NOO v8 통합 모델 준비 및 추론 검사 중")
      command = "poll " + NOO_MODEL + (" progress" if detailed else "")
    elif detailed and command.startswith("poll ") and (step := _noo_progress(result)):
      progress.report("waiting", step[1], f"NOO v8 {step[0]} {step[1]:.0%}")
    elif result != "busy" or not command.startswith("start ") or time.monotonic() - started >= 60.:
      break
    for _ in range(10):
      time.sleep(.1)
      check()

  if result == "ready":
    try:
      response = reconnect()
      check()
      if response.get("ssikssik_noo_v8_graph") not in (
        (NOO_INTEGRATED_SHA, NOO_S2B_SHA) if prefer_s2b else (NOO_INTEGRATED_SHA,)
      ):
        client.orin_noo_v8 = False
        raise NooUnavailable("integrated model not confirmed")
      return response
    except NooUnavailable:
      result = "fallback"
  if result not in ("fallback", "deferred", "timeout", "busy", "failed"):
    raise ValueError("unexpected NOO v8 update reply")
  # Do not write the active model slot. The manager selects the regular V3
  # graph on the next offroad tick. A new opt-in is required to retry.
  check()
  op.put("JetlinkOrinNooV8", False, block=True)
  if op.get("JetlinkOrinNooV8") is not False:
    raise RuntimeError("could not disable NOO v8")
  gadget.log.warning("JetLink NOO v8 %s, returning to V3", result)
  progress.report("failed", 1., "NOO v8을 준비할 수 없어 기존 V3로 복귀합니다. 다시 켜면 재시도합니다.")
  return None


def _cooling_down(version):
  try:
    delay = {version: 1800, "check " + version: 60}.get(ATTEMPT.read_text(), 0)
    return 0 <= time.time() - ATTEMPT.stat().st_mtime < delay
  except FileNotFoundError:
    return False


def request_in_park(op):
  """Ask modeld for the link when a server update is due in Park with the ignition on.

  modeld holds the link for the whole drive, so nothing else would look again.
  Each request costs a reconnect. Space them out, also when the update fails."""
  global _park_check
  now = time.monotonic()
  if now < _park_check or not park.in_park() or park.pending():
    return
  _park_check = now + 5.
  if op.get(USB_KEY) is not True or not gadget.host_attached() or gadget.pending_shutdown() is not None:
    return
  # No record yet: this server has never been asked for its version.
  if record := _read_version(op):
    release = next_release(record.get("version"), record.get("trt11") is True)
    if release is None or _cooling_down(release[0]):
      return
  _park_check = now + PARK_RETRY
  park.request()


def update(op, client, hello, stopped, progress):
  trt11 = trt11_peer(hello)
  release = next_release(hello.get("ssikssik_update_v1"), trt11)
  if release is None or not permitted(op, stopped):
    return False
  version, digest = release
  if hello.get("engine_state") in ("building", "loading") or client.name != "provision":
    return False
  if _cooling_down(version):
    return False

  def check():
    if not permitted(op, stopped):
      raise InterruptedError("left the offroad update window")

  def exchange(line):
    check()
    return _exchange(client, line)

  progress.report("download", 0., "젯링크 서버 업데이트 확인 중")
  root = Path(op.model_root()) / "jetlink"
  root.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryFile(dir=root) as source:
    _mark_attempt("check " + version)
    try:
      download(source, check, version, digest, trt11)
    except Exception:
      if source.tell():
        _mark_attempt(version)
      raise
    _mark_attempt(version)
    check()
    transfer(source, exchange, progress, version)
  # "queued" only means the receiver accepted the package. Keep the previous
  # version until the restarted server identifies itself on the next hello.
  _save_version(op, {**_read_version(op), "queued": version, "queued_at": int(time.time())})
  progress.report("waiting", 1., "젯링크 서버 재시작 중")
  return True
