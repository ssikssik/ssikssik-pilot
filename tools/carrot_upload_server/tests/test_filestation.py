import os
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

COMPOSE = Path(__file__).resolve().parents[1] / "compose.filestation.yml"


@pytest.fixture
def exporter(tmp_path):
  project = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))
  service = project["services"]["file-station"]
  assert project["volumes"]["upload_logs"] == {"external": True, "name": "ssikssik-upload_upload_logs"}
  assert service["volumes"] == ["upload_logs:/source:ro", {
    "type": "bind", "source": "/volume1/docker/ssikssik-upload/logs", "target": "/export", "bind": {"create_host_path": False},
  }]
  assert service["network_mode"] == "none" and service["read_only"]
  assert service["cap_drop"] == ["ALL"] and set(service["cap_add"]) == {"SETGID", "SETUID"}
  assert service["command"][:-1] == ["python", "-IBu", "-c"]
  source, target = tmp_path / "data", tmp_path / "logs"
  source.mkdir()
  target.mkdir()
  script = {"__name__": "export_test"}
  exec(compile(service["command"][-1], str(COMPOSE), "exec"), script)
  script.update(SOURCE=source, TARGET=target, RESERVE=0)
  return source, target, lambda: script["sync"](os.getuid())


def put(root, relative, data):
  file = root / relative
  file.parent.mkdir(parents=True, exist_ok=True)
  file.write_bytes(data)
  return file


def test_backfill_follow_and_skip_private_state(exporter):
  src, dst, sync = exporter
  drive = "routes/TEST 0123456789abcdef/route--0/rlog.zst"
  diag = "main/TEST 0123456789abcdef/onroad-20261213-001000-main.txt"
  for name in ("tmux/.state/uploads.sqlite3", "tmux/.state/manifests/test/test.json",
               "main/TEST 0123456789abcdef/.carrot-incoming-01/tmux.log", "routes/TEST 0123456789abcdef/route--0/.qcamera.ts.tmp.part"):
    put(src, name, b"hidden")
  put(src, drive, b"data")
  assert sync() == (1, 0)
  assert sync() == (0, 0)
  put(src, diag, b"diagnostic")
  assert sync() == (1, 0)
  assert {str(p.relative_to(dst)) for p in dst.rglob("*") if p.is_file()} == {drive, diag}
  assert (dst / diag).read_bytes() == b"diagnostic"
  assert (dst / drive).read_bytes() == (src / drive).read_bytes() == b"data"


def test_keep_local_edits_and_new_versions(exporter):
  src, dst, sync = exporter
  name = "routes/TEST 0123456789abcdef/route--0/qcamera.ts"
  original = put(src, name, b"new video")
  existing = put(dst, name, b"edited")
  assert sync() == (1, 0)
  assert sync() == (0, 0)
  assert existing.read_bytes() == b"edited"
  assert existing.with_name(f"{original.stat().st_mtime_ns}-qcamera.ts").read_bytes() == b"new video"


def test_refuse_symlinks(exporter, tmp_path):
  src, dst, sync = exporter
  other = tmp_path / "elsewhere"
  other.mkdir()
  real = put(src, "main/TEST 0123456789abcdef/test.txt", b"content")
  (src / "other").symlink_to(real.parent.parent)
  real.with_name("alias.txt").symlink_to(real)
  (dst / "main").symlink_to(other)
  assert sync() == (0, 1)
  assert not list(other.iterdir())
  (dst / "main").unlink()
  assert sync() == (1, 0)
  assert not list(dst.rglob("alias.txt")) and not (dst / "other").exists()


def test_space_and_failed_publication(exporter, monkeypatch):
  src, dst, sync = exporter
  path = "main/TEST 0123456789abcdef/toggles-20261213-001000.json"
  put(src, path, b"{}")
  with monkeypatch.context() as patch:
    patch.setattr(os, "fstatvfs", lambda _: SimpleNamespace(f_bavail=0, f_frsize=4096))
    assert sync() == (0, 1)
    assert not (dst / path).exists()

  def interrupt(*args, **kwargs):
    raise OSError("interrupted")

  with monkeypatch.context() as patch:
    patch.setattr(os, "link", interrupt)
    assert sync() == (0, 1)
    assert not (dst / path).exists()
    assert not list(dst.rglob("*.part"))
  assert sync() == (1, 0)
