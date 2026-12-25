import base64
import contextlib
import http.server
import socket
import subprocess
import tempfile
import threading
import time
from types import SimpleNamespace

import pytest

import ssikssik_jetpack as jetpack
import ssikssik_update as receiver

PLAN = """Inst nvidia-l4t-core [39.2.1-20260901] (39.2.2-20261101 repo:r39.2/main [arm64])
Inst libnvinfer11 (11.4.1.31-1+cuda13.4 repo:r39.2/main [arm64])
Inst libnvinfer-plugin11 (11.4.1.31-1+cuda13.4 repo:r39.2/main [arm64])
Inst libnvonnxparsers11 (11.4.1.31-1+cuda13.4 repo:r39.2/main [arm64])
"""


@pytest.fixture
def host(tmp_path, monkeypatch):
  for name in ("STATE_DIR", "RUN_DIR", "UNIT_PATH", "AWAKE_LOCK", "BOOT_ID"):
    monkeypatch.setattr(jetpack, name, tmp_path / name)
  (tmp_path / "BOOT_ID").write_text("boot-a\n")
  calls = []
  monkeypatch.setattr(jetpack.subprocess, "run", lambda args, **_: calls.append(args) or SimpleNamespace(returncode=0, stdout="", stderr=""))
  monkeypatch.setattr(jetpack.time, "sleep", lambda _: calls.append("sleep"))
  monkeypatch.setattr(jetpack, "package_version", lambda _: "39.2.1-20260901")
  steps = ("check", "download_server", "install", "finish")
  for name in steps:
    monkeypatch.setattr(jetpack, name, lambda *_, name=name: calls.append((name, jetpack.load()["phase"])))
  monkeypatch.setattr(jetpack, "run_apt", lambda *_: True)
  return SimpleNamespace(calls=calls, steps=lambda: [c for c in calls if isinstance(c, tuple) and c[0] != "apt-get"])


def test_receiver_only_forwards_the_fixed_requests(tmp_path, monkeypatch):
  monkeypatch.setattr(receiver, "ROOT", tmp_path)
  (tmp_path / "0.9/bin").mkdir(parents=True)
  (tmp_path / "0.9/VERSION").write_text("0.11.2-ssikssik-0.9.4e")
  (tmp_path / "current").symlink_to(tmp_path / "0.9")
  monkeypatch.setattr(receiver.signal, "signal", lambda *_: None)
  ran = []
  monkeypatch.setattr(receiver.os, "execv", lambda path, args: ran.append(args[1:]))
  for request, action in (("jetpack-status-1", "status"), ("jetpack-7.2.2-1", "start"), ("jetpack-status-2", "status-usb"),
                          ("jetpack-7.2.2-2", "start-usb"), ("jetpack-net-1", "net")):
    monkeypatch.setattr(receiver, "receive", lambda _, request=request: request)
    receiver.main()
    assert ran.pop() == ["-I", "-B", "-u", str((tmp_path / "0.9").resolve() / "bin/ssikssik_jetpack.py"), action]
  for request in ("jetpack-7.2.3-1", "jetpack-7.2.2-1 now", "jetpack"):
    monkeypatch.setattr(receiver, "receive", lambda _, request=request: request)
    with pytest.raises(ValueError):
      receiver.main()
  assert not ran


def test_plan_accepts_only_the_tested_releases(monkeypatch):
  monkeypatch.setattr(jetpack, "package_version", lambda _: "")
  jetpack.check_plan(PLAN)
  for plan, reason in ((PLAN + "Remv jetlink-custom [1]\n", "plan"), (PLAN.replace("39.2.2", "39.2.3"), "version"),
                       (PLAN.replace("11.4.1.31", "11.5.0.1"), "version"), ("", "version")):
    with pytest.raises(jetpack.Stop, match=reason):
      jetpack.check_plan(plan)
  # A retry after the packages were installed has nothing left to plan.
  monkeypatch.setattr(jetpack, "package_version", lambda name: "39.2.2-1" if name == "nvidia-l4t-core" else "11.4.1.31-1")
  jetpack.check_plan("")


def test_space_counts_the_download_and_the_installed_files():
  text = "Need to get 1,234 MB/1.5 GB of archives.\nAfter this operation, 1,000 MB of additional disk space will be used.\n"
  assert jetpack.needed_space(text) == 2_234_000_000 + jetpack.RESERVE
  assert jetpack.needed_space("Need to get 0 B of archives.") == jetpack.RESERVE


def test_upgrade_then_finishes_after_the_reboot(host):
  jetpack.touch_lease()
  jetpack.save("check")
  jetpack.run()
  assert host.steps() == [("check", "check"), ("download_server", "download"), ("install", "install")]
  assert jetpack.load() == {"phase": "reboot", "boot": "boot-a"} and host.calls[-1] == ["systemctl", "reboot"]
  assert jetpack.status() == "jetpack 39.2.1 reboot 0 -"
  # Started again in the same boot: only repeat the reboot.
  jetpack.run()
  assert len(host.steps()) == 3 and host.calls[-1] == ["systemctl", "reboot"]
  jetpack.BOOT_ID.write_text("boot-b\n")
  jetpack.run()
  assert host.steps()[3:] == [("finish", "finish")] and jetpack.load() == {"phase": "done"}
  jetpack.run()
  assert len(host.steps()) == 4


def test_power_loss_resumes_the_installation_without_a_comma(host, monkeypatch):
  monkeypatch.setattr(jetpack, "check", lambda _: pytest.fail("planned a half-installed system"))
  monkeypatch.setattr(jetpack, "time", SimpleNamespace(sleep=lambda _: jetpack.touch_lease(), monotonic=lambda: 100.))
  jetpack.save("install")
  jetpack.run()
  assert host.steps() == [("install", "install")] and jetpack.load()["phase"] == "reboot"


def test_installation_waits_for_a_parked_comma(host, monkeypatch):
  now = [100.]
  def wait(_):
    assert jetpack.load()["phase"] == "ready"
    now[0] += 60
    if now[0] > 300:
      jetpack.touch_lease()
  monkeypatch.setattr(jetpack, "time", SimpleNamespace(sleep=wait, monotonic=lambda: now[0]))
  jetpack.save("check")
  monkeypatch.setattr(jetpack, "install", lambda: (_ for _ in ()).throw(jetpack.Stop("install")))
  jetpack.touch_lease()
  now[0] += jetpack.LEASE
  jetpack.run()
  assert now[0] > 300 and jetpack.load() == {"phase": "failed", "error": "install"}
  assert jetpack.status().endswith(" failed 0 install")
  assert ["systemctl", "disable", jetpack.UNIT] in host.calls


def test_second_press_never_restarts_running_work(host):
  jetpack.begin()
  assert ["systemctl", "start", "--no-block", jetpack.UNIT] in host.calls
  assert (jetpack.STATE_DIR / "ssikssik_jetpack.py").read_bytes() == jetpack.Path(jetpack.__file__).read_bytes()
  jetpack.save("install")
  jetpack.begin()
  assert jetpack.load()["phase"] == "install"


def test_unexpected_error_is_reported_without_details(host, monkeypatch):
  monkeypatch.setattr(jetpack, "check", lambda _: (_ for _ in ()).throw(subprocess.TimeoutExpired("secret", 1)))
  jetpack.save("check")
  jetpack.run()
  assert jetpack.status() == "jetpack 39.2.1 failed 0 internal"


def test_installed_jetpack_packages_are_upgraded_by_name(monkeypatch):
  installed = {"nvidia-jetpack-runtime": "7.2.1-b49"}
  monkeypatch.setattr(jetpack, "package_version", lambda name: installed.get(name, ""))
  command = jetpack.upgrade("-s")
  assert "--no-remove" in command
  assert command[command.index("dist-upgrade"):] == ("dist-upgrade", *jetpack.TRT_PACKAGES, "nvidia-jetpack-runtime")


def comma(name=""):
  """What the comma does with one helper session, without its server list."""
  streams = {}
  out = bytearray()
  def frame(stream, kind, data=b""):
    out.extend(jetpack.FRAME.pack(stream, kind, len(data)) + data)
  def exchange(blob):
    for stream, kind, data in jetpack.frames(blob):
      if kind == jetpack.OPEN:
        host, port = data.decode().rsplit(":", 1)
        if name and host != name:
          frame(stream, jetpack.CLOSE)
          continue
        streams[stream] = socket.create_connection(("127.0.0.1", int(port)), 5)
        streams[stream].settimeout(0.05)
        frame(stream, jetpack.OPENED)
      elif kind == jetpack.DATA:
        streams[stream].sendall(data)
      elif stream in streams:
        streams.pop(stream).close()
    for stream, sock in list(streams.items()):
      with contextlib.suppress(TimeoutError):
        data = sock.recv(jetpack.BLOCK)
        frame(stream, jetpack.DATA if data else jetpack.CLOSE, data)
        if not data:
          streams.pop(stream).close()
    reply = bytes(out)
    out.clear()
    return reply
  exchange.streams = streams
  return exchange


@pytest.fixture
def relay(monkeypatch):
  # A socket path has to stay short.
  with tempfile.TemporaryDirectory(dir="/tmp") as folder:
    monkeypatch.setattr(jetpack, "RUN_DIR", jetpack.Path(folder))
    yield jetpack.Relay()


@pytest.fixture
def web():
  class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
      paths.append(self.path)
      body = bytes(range(256)) * 4000
      self.send_response(200)
      self.send_header("Content-Length", str(len(body)))
      self.end_headers()
      self.wfile.write(body)

    def log_message(self, *_):
      pass
  paths = []
  server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
  threading.Thread(target=server.serve_forever, daemon=True).start()
  yield f"http://localhost:{server.server_port}/file", paths
  server.shutdown()
  server.server_close()


@contextlib.contextmanager
def connected(relay, exchange):
  stop = threading.Event()
  conn = socket.socket(socket.AF_UNIX)
  conn.connect(str(jetpack.RUN_DIR / "usb.sock"))
  conn.settimeout(10)
  def work():
    blob = b""
    with contextlib.suppress(OSError, EOFError):
      while not stop.is_set():
        conn.sendall(jetpack.struct.pack(">I", len(blob)) + blob)
        blob = exchange(jetpack.read_exact(conn, jetpack.struct.unpack(">I", jetpack.read_exact(conn, 4))[0]))
        time.sleep(0.001)
  thread = threading.Thread(target=work)
  thread.start()
  try:
    while not relay.connected():
      time.sleep(0.01)
    yield conn
  finally:
    stop.set()
    thread.join()
    conn.close()
    for stream in exchange.streams.values():
      stream.close()


def test_downloads_through_the_comma_arrive_complete(relay, web):
  url, paths = web
  with connected(relay, comma()):
    results = []
    threads = [threading.Thread(target=lambda: results.append(jetpack.fetch(url, 1 << 21, relay.port))) for _ in range(3)]
    for thread in threads:
      thread.start()
    for thread in threads:
      thread.join()
  assert results == [bytes(range(256)) * 4000] * 3
  assert paths == [url] * 3  # Origin servers accept the absolute form.
  with pytest.raises(jetpack.Stop, match="network"):
    jetpack.fetch(url, 1 << 21, relay.port)


def test_a_server_the_comma_refuses_is_a_network_error(relay, web):
  with connected(relay, comma("github.com")):
    for url in (web[0], web[0].replace("http:", "https:")):
      with pytest.raises(jetpack.Stop, match="network"):
        jetpack.fetch(url, 1 << 21, relay.port)
  assert not web[1]


def test_losing_the_comma_ends_the_download(relay):
  with socket.create_server(("127.0.0.1", 0)) as silent, connected(relay, comma()) as conn:
    port = silent.getsockname()[1]
    threading.Timer(0.5, lambda: conn.shutdown(socket.SHUT_RDWR)).start()
    with pytest.raises(jetpack.Stop, match="network"):
      jetpack.fetch(f"http://localhost:{port}/", 100, relay.port)
  assert not relay.clients


def test_a_truncated_download_is_a_network_error():
  with socket.create_server(("127.0.0.1", 0)) as server:
    def serve():
      conn, _ = server.accept()
      with conn:
        conn.recv(4096)
        conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Length: 9\r\n\r\nshort")
    threading.Thread(target=serve, daemon=True).start()
    with pytest.raises(jetpack.Stop, match="network"):
      jetpack.fetch(f"http://localhost:{server.getsockname()[1]}/", 100)


# The helper is its own process. Its exit closes the socket.
@pytest.mark.filterwarnings("ignore::pytest.PytestUnraisableExceptionWarning")
def test_usb_helper_carries_blobs_and_the_consent(relay, monkeypatch, capfd):
  monkeypatch.setattr(jetpack, "package_version", lambda _: "39.2.1-20260901")
  jetpack.STATE_DIR, state = jetpack.RUN_DIR, jetpack.STATE_DIR
  source, sink = jetpack.os.pipe()
  try:
    jetpack.save("confirm", mb=2900)
    (jetpack.RUN_DIR / "usb-wanted").touch()
    with jetpack.os.fdopen(source) as stdin:
      monkeypatch.setattr(jetpack.sys, "stdin", stdin)
      jetpack.os.write(sink, b"net \nstatus\napprove\n")
      jetpack.os.close(sink)
      jetpack.serve_net()
  finally:
    jetpack.STATE_DIR = state
  line = "jetpack 39.2.1 confirm 0 - usb 2900"
  assert capfd.readouterr().out.splitlines() == [line, "net " + base64.b64encode(b"").decode(), line, line]
  assert (jetpack.RUN_DIR / "approved").exists() and jetpack.parked()


def test_only_a_comma_that_can_share_sees_the_new_answer(host):
  jetpack.save("confirm", mb=5)
  (jetpack.RUN_DIR / "usb-wanted").touch()
  assert jetpack.status() == "jetpack 39.2.1 download 0 -"
  assert jetpack.status(usb=True) == "jetpack 39.2.1 confirm 0 - usb 5"
  jetpack.close("failed", error="data")
  assert jetpack.status(usb=True) == "jetpack 39.2.1 failed 0 data - 0"


@pytest.fixture
def network(host, monkeypatch):
  """The comma connects after three waits."""
  link = SimpleNamespace(up=False, port=99)
  link.connected = lambda: link.up
  monkeypatch.setattr(jetpack, "Relay", lambda: link)
  monkeypatch.setattr(jetpack.time, "sleep", lambda _: host.calls.append("sleep") or jetpack.touch_lease())
  jetpack.touch_lease()
  return SimpleNamespace(link=link, net=jetpack.Network(), calls=host.calls)


def test_the_comma_is_used_only_after_the_own_connection_fails(network):
  tried = []
  network.net.online(tried.append)
  assert tried == [None] and network.net.relay is None and not (jetpack.RUN_DIR / "usb-wanted").exists()

  def step(port):
    tried.append(port)
    if port is None or len(tried) < 5:
      raise jetpack.Stop("network")
    return "ok"
  network.link.up = True
  assert network.net.online(step, before=lambda: tried.append("asked")) == "ok"
  assert tried == [None, None, "asked", 99, "asked", 99]
  assert (jetpack.RUN_DIR / "usb-wanted").exists()
  # It stays with the comma for the rest of this upgrade.
  assert network.net.online(lambda port: port) == 99
  with pytest.raises(jetpack.Stop, match="space"):
    network.net.online(lambda _: (_ for _ in ()).throw(jetpack.Stop("space")))


def test_without_a_sharing_comma_the_failure_is_reported(network):
  def step(_):
    raise jetpack.Stop("network")
  with pytest.raises(jetpack.Stop, match="network"):
    network.net.online(step)
  assert network.calls.count("sleep") == jetpack.USB_WAIT
  network.link.up = True
  tried = []
  with pytest.raises(jetpack.Stop, match="network"):
    network.net.online(step, before=lambda: tried.append(1))
  assert len(tried) == jetpack.USB_ATTEMPTS
  # A connection that never lasts ends too.
  answers = iter([True, False] * 99)
  network.link.connected = lambda: next(answers)
  tried.clear()
  with pytest.raises(jetpack.Stop, match="network"):
    network.net.online(step, before=lambda: tried.append(1))
  assert len(tried) == jetpack.USB_LOSSES


def test_cellular_data_waits_for_the_user(network, monkeypatch):
  monkeypatch.setattr(jetpack, "summary", lambda: "Need to get 2,900 MB of archives.\n")
  (jetpack.RUN_DIR / "approved").touch()  # An older consent does not count.
  with pytest.raises(jetpack.Stop, match="data"):
    jetpack.confirm_data()
  assert network.calls.count("sleep") == jetpack.CONFIRM_WAIT
  assert jetpack.load() == {"phase": "confirm", "mb": 2967}
  monkeypatch.setattr(jetpack.time, "sleep", lambda _: (jetpack.RUN_DIR / "approved").touch())
  jetpack.confirm_data()
  assert jetpack.load() == {"phase": "download"}


def test_apt_gets_a_proxy_only_for_the_fixed_servers(monkeypatch):
  ran = []
  class Child(SimpleNamespace):
    def __enter__(self):
      return self

    def __exit__(self, *_):
      pass
  monkeypatch.setattr(jetpack.subprocess, "Popen", lambda args, **_: ran.append(args) or Child(returncode=0))
  assert jetpack.run_apt(("apt-get", "update"), "dlstatus") and not any("Proxy" in part for part in ran.pop())
  assert jetpack.run_apt(("apt-get", "update"), "dlstatus", 99)
  assert [part for part in ran[0] if "Proxy" in part] == [
    f"Acquire::{scheme}::Proxy::{host}=http://127.0.0.1:99" for scheme in ("http", "https") for host in jetpack.APT_HOSTS]
  assert ran[0][0] == "apt-get" and ran[0][-1] == "update"


@pytest.fixture
def cleaner(tmp_path, monkeypatch):
  for name in ("STATE_DIR", "RUN_DIR", "AWAKE_LOCK"):
    monkeypatch.setattr(jetpack, name, tmp_path / name)
  monkeypatch.setattr(jetpack.signal, "signal", lambda *_: None)
  versions = {"nvidia-l4t-core": "39.2.2-1", **dict.fromkeys(jetpack.TRT_PACKAGES, "11.4.1.31-1")}
  monkeypatch.setattr(jetpack, "package_version", lambda name: versions.get(name, ""))
  case = SimpleNamespace(cache=tmp_path / "cache", versions=versions, extra="", removed=[],
                         states={"libnvinfer10": "installed", "libnvinfer-plugin10": "half-installed", "libnvinfer-lean10": "config-files"})

  def capture(*args, **_):
    if args[0] == "dpkg-query":
      return SimpleNamespace(returncode=1, stdout="".join(f"{name} {state}\n" for name, state in case.states.items()), stderr="")
    names = args[args.index("remove") + 1:]
    if "-s" not in args:
      case.removed.append(names)
    return SimpleNamespace(returncode=0, stdout="".join(f"Remv {name} [10]\n" for name in names) + case.extra, stderr="")
  monkeypatch.setattr(jetpack, "capture", capture)
  (case.cache / "engines").mkdir(parents=True)
  sha = "ab" * 32
  (case.cache / "last-loaded.json").write_text(f'{{"sha256": "{sha}", "frame_skip": 4}}')
  case.plan = case.cache / "engines" / f"{sha[:16]}.trt11.4.1.31.Orin-sm87.plan"
  case.plan.touch()
  case.plan.with_name(case.plan.name.removesuffix(".plan") + ".json").touch()
  return case


def test_old_tensorrt_goes_once_the_new_engine_was_loaded(cleaner):
  jetpack.clean(cleaner.cache)
  assert cleaner.removed == [("libnvinfer10", "libnvinfer-plugin10")]
  cleaner.states = {"libnvinfer10": "config-files"}
  jetpack.clean(cleaner.cache)
  assert len(cleaner.removed) == 1


@pytest.mark.parametrize("reason", ["old engine", "no sidecar", "no record", "bad record", "jetpack 7.2.1", "no tensorrt 11",
                                    "upgrade running", "another package", "an installation"])
def test_old_tensorrt_stays_when_anything_may_need_it(cleaner, reason):
  if reason == "old engine":
    cleaner.plan.rename(cleaner.plan.with_name(cleaner.plan.name.replace("trt11.4.1.31", "trt10.16.2.10")))
  elif reason == "no sidecar":
    cleaner.plan.with_name(cleaner.plan.name.removesuffix(".plan") + ".json").unlink()
  elif reason == "no record":
    (cleaner.cache / "last-loaded.json").unlink()
  elif reason == "bad record":
    (cleaner.cache / "last-loaded.json").write_text('{"sha256": "*"}')
  elif reason == "jetpack 7.2.1":
    cleaner.versions["nvidia-l4t-core"] = "39.2.1-1"
  elif reason == "no tensorrt 11":
    del cleaner.versions["libnvinfer-plugin11"]
  elif reason == "upgrade running":
    jetpack.save("finish")
  elif reason == "another package":
    cleaner.extra = "Remv deepstream [8]\n"
  else:
    cleaner.extra = "Inst something (1 repo [arm64])\n"
  jetpack.clean(cleaner.cache)
  assert not cleaner.removed
