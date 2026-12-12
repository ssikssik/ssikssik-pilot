import asyncio
import os
import signal
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from aiohttp import FormData
from aiohttp.test_utils import TestClient, TestServer

from ..server import Config, create_app
from .test_server import CLIENT_IP, DEVICE, session

ROOT = Path(__file__).resolve().parents[1]
PROJECT = yaml.safe_load((ROOT / "compose.filestation.yml").read_text(encoding="utf-8"))
SERVICES = PROJECT["services"]
APP = SERVICES["ssikssik-upload"]


def test_direct_mount_and_standalone_server():
  assert set(SERVICES) == {"storage", "dependencies", "ssikssik-upload"}
  bind = {"type": "bind", "source": "./logs", "target": "/logs", "bind": {"create_host_path": False}}
  assert APP["volumes"] == [bind, "receiver_state:/private", "packages:/packages:ro"]
  assert SERVICES["storage"]["volumes"] == [dict(bind, read_only=True), "receiver_state:/private", "packages:/packages"]
  assert SERVICES["dependencies"]["volumes"] == ["packages:/packages"]
  assert APP["environment"]["CARROT_UPLOAD_ROOT"] == "/logs"
  assert APP["environment"]["CARROT_UPLOAD_DB"] == "/private/db/uploads.sqlite3"
  assert APP["read_only"] and APP["ports"] == ["127.0.0.1:18080:8080"]
  assert APP["cap_drop"] == ["ALL"] and set(APP["cap_add"]) == {"SETUID", "SETGID"}
  assert APP["command"][:3] == ["python", "-IBu", "-c"]
  for name, service in SERVICES.items():
    compile(service["command"][3], name, "exec")
  # Compose expands each pair of dollar signs to one literal dollar sign.
  assert APP["command"][4].replace("$$", "$") == (ROOT / "server.py").read_text(encoding="utf-8")
  assert (ROOT / "requirements.txt").read_text().strip() in SERVICES["dependencies"]["command"][3]


def launch_probe(folder, monkeypatch, uid=1037):
  # Intercept privilege changes, never change the test runner's UID, groups or umask.
  steps = []
  def fake_os(name):
    return lambda *args: steps.append((name, *args))

  with monkeypatch.context() as patch:
    patch.setenv("CARROT_UPLOAD_ROOT", str(folder))
    patch.setattr(sys, "argv", ["-c", "steps.append(('serve',))"])
    patch.setattr(sys, "path", sys.path.copy())
    patch.setattr(signal, "signal", lambda *_: None)
    patch.setattr(os, "getresuid", lambda: (uid,) * 3, raising=False)
    for name in ("umask", "setgroups", "setgid", "setuid"):
      patch.setattr(os, name, fake_os(name))
    real_stat = Path.stat
    patch.setattr(Path, "stat", lambda p, **kw: SimpleNamespace(st_uid=uid, st_gid=100) if p == folder else real_stat(p, **kw))
    exec(APP["command"][3], {"steps": steps})
  return steps


def test_folder_owner_and_startup_probe(tmp_path, monkeypatch):
  logs = tmp_path / "logs"
  logs.mkdir()
  old = logs / "data"
  old.mkdir()
  (old / "keep").write_bytes(b"existing")
  for _ in range(2):
    assert launch_probe(logs, monkeypatch) == [
      ("umask", 0o077), ("setgroups", []), ("setgid", 100), ("setuid", 1037), ("serve",),
    ]
    assert not list((logs / "routes").iterdir())
    assert not list((logs / "main").iterdir())
    assert (old / "keep").read_bytes() == b"existing"


def test_refuse_unsafe_owner_or_symlink(tmp_path, monkeypatch):
  for owner in (0, 65534):
    with pytest.raises(RuntimeError, match="DSM user"):
      launch_probe(tmp_path, monkeypatch, owner)
  (tmp_path / "routes").symlink_to(tmp_path)
  with pytest.raises(RuntimeError, match="symlink"):
    launch_probe(tmp_path, monkeypatch)


def test_unrelated_io_error_prevents_listening(tmp_path, monkeypatch):
  def fail(*args, **kwargs):
    raise OSError("disk error")

  monkeypatch.setattr(tempfile, "NamedTemporaryFile", fail)
  with pytest.raises(OSError, match="disk error"):
    launch_probe(tmp_path, monkeypatch)


@pytest.mark.parametrize("stage", ["routes", "main"])
def test_permission_retry_without_container_restart(tmp_path, monkeypatch, capsys, stage):
  attempts = []
  mkdir = Path.mkdir
  probe = tempfile.NamedTemporaryFile

  def try_mkdir(path, *args, **kwargs):
    if stage == "routes" and path.name == stage and len(attempts) < 2:
      raise PermissionError(13, "Permission denied", str(path))
    return mkdir(path, *args, **kwargs)

  def try_write(*args, **kwargs):
    if stage == "main" and kwargs["dir"].name == stage and len(attempts) < 2:
      raise PermissionError(13, "Permission denied", str(kwargs["dir"]))
    return probe(*args, **kwargs)

  def retry(seconds):
    attempts.append(seconds)
    assert len(attempts) <= 2

  monkeypatch.setattr(Path, "mkdir", try_mkdir)
  monkeypatch.setattr(tempfile, "NamedTemporaryFile", try_write)
  monkeypatch.setattr(time, "sleep", retry)
  steps = launch_probe(tmp_path, monkeypatch)
  assert attempts == [15, 15]
  assert steps.count(("serve",)) == steps.count(("setuid", 1037)) == 1
  output = capsys.readouterr().out
  assert output.count("쓰기 권한 대기 중") == 1
  assert f"/{stage} " in output and "direct storage ready" in output
  assert not list(tmp_path.rglob(".ssikssik-check-*"))


def test_uploads_go_directly_to_file_station(tmp_path):
  async def run():
    logs = tmp_path / "logs"
    db = tmp_path / "private" / "db" / "uploads.sqlite3"
    config = Config(storage_root=logs, db_path=db, min_free_bytes=0)
    async with TestClient(TestServer(create_app(config, start_cleanup=False))) as client:
      token = await session(client)
      headers = {"Authorization": f"Bearer {token}", "X-File-Size": "4", "X-Forwarded-For": CLIENT_IP}
      response = await client.put(f"/api/v1/upload/{DEVICE}/trip--0/rlog.zst", data=b"test", headers=headers)
      assert response.status == 200
      assert (logs / "routes" / f"TEST {DEVICE}" / "trip--0" / "rlog.zst").read_bytes() == b"test"
      token = await session(client, purpose="tmux", metadata={"branch": "main"})
      form = FormData()
      form.add_field("files[0]", b"diagnostic", filename="tmux.log")
      form.add_field("files[1]", b"{}", filename="toggle_values.json")
      headers = {"Authorization": f"Bearer {token}", "X-Forwarded-For": CLIENT_IP}
      response = await client.post("/api/v1/tmux/upload", data=form, headers=headers)
      assert response.status == 200
      diagnostics = logs / "main" / f"TEST {DEVICE}"
      assert next(diagnostics.glob("*.txt")).read_bytes() == b"diagnostic"
      assert next(diagnostics.glob("*.json")).read_bytes() == b"{}"
      assert db.is_file()
      assert len([p for p in logs.rglob("*") if p.is_file()]) == 3

  asyncio.run(run())
