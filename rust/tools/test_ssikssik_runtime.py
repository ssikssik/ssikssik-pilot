import io
import json
import re
import runpy
import tarfile
from pathlib import Path

import pytest

from rust.tools import ssikssik_runtime as runtime


def archive(*items):
  stream = io.BytesIO()
  with tarfile.open(fileobj=stream, mode="w") as out:
    for path, data in items:
      entry = tarfile.TarInfo(path)
      if isinstance(data, str):
        entry.type, entry.linkname = tarfile.SYMTYPE, data
      else:
        entry.size = len(data)
      out.addfile(entry, None if isinstance(data, str) else io.BytesIO(data))
  stream.seek(0)
  return stream


def test_pins_accept_only_ordered_verified_parts(tmp_path):
  cache, pins = tmp_path / "cache", tmp_path / "pins"
  cache.mkdir()
  parts = [tmp_path / "assets.tar.zst.000", cache / "cheddar.tar.zst.000"]
  for part in parts:
    part.write_bytes(part.name.encode())
  pins.write_text("".join(f"{runtime.digest(part)}  {part.name}\n" for part in parts))
  assert runtime.inputs("unused", tmp_path, cache, pins) == {"assets": parts[:1], "cheddar": parts[1:]}
  parts[1].write_bytes(b"damaged")
  with pytest.raises(ValueError, match="SHA-256"):
    runtime.inputs("unused", tmp_path, cache, pins)
  pins.write_text(pins.read_text().replace("assets.tar.zst.000", "assets.tar.zst.001"))
  with pytest.raises(ValueError, match="unordered"):
    runtime.inputs("unused", tmp_path, cache, pins)


def test_archive_never_replaces_checkout_firmware_or_driver(tmp_path):
  runtime.extract(archive(("./panda/board/obj/panda.bin.signed", b"old"), ("./rust/bin/openpilot-manager", b"old"),
                          ("./rust/bin/driver-models/current.json", b"old"), ("./rust/bin/lib/libsample.so.1", b"library"),
                          ("./rust/bin/lib/libsample.so", "libsample.so.1")), tmp_path)
  assert not (tmp_path / "panda").exists()
  assert not (tmp_path / "rust/bin/openpilot-manager").exists()
  assert not (tmp_path / "rust/bin/driver-models").exists()
  assert (tmp_path / "rust/bin/lib/libsample.so").read_bytes() == b"library"


@pytest.mark.parametrize("item", [("rust/bin/../../../outside", b"bad"), ("/absolute", b"bad"), ("rust/bin/lib/escape", "../../../../outside"),
                                  ("rust/bin/other", "sibling")])
def test_unsafe_archive_paths_and_links_are_rejected(tmp_path, item):
  with pytest.raises(ValueError):
    runtime.extract(archive(item), tmp_path)


def test_rejects_empty_files_lfs_and_broken_links(tmp_path):
  path = tmp_path / "model"
  for data in (b"", b"version https://git-lfs.github.com/spec/v1\noid sha256:abcd"):
    path.write_bytes(data)
    with pytest.raises(ValueError):
      runtime.manifest(tmp_path, "a" * 40)
  path.unlink()
  path.symlink_to("missing")
  with pytest.raises(ValueError):
    runtime.manifest(tmp_path, "a" * 40)


def test_current_dbc_overlay_and_manifest(tmp_path, monkeypatch):
  root = tmp_path / "package"
  dbc = Path("opendbc_repo/opendbc/dbc/sample.dbc")
  source = tmp_path / dbc
  source.parent.mkdir(parents=True)
  source.write_bytes(b"current")
  destination = root / "rust/bin/radarcan-dbc" / dbc.name
  destination.parent.mkdir(parents=True)
  destination.write_bytes(b"old")
  monkeypatch.setattr(runtime, "ROOT", tmp_path)
  monkeypatch.setattr(runtime, "git", lambda *args: f"{dbc}\0")
  runtime.copy_source(root)
  assert destination.read_bytes() == b"current"
  runtime.manifest(root, "a" * 40)
  entry, = json.loads((root / "rust/runtime-manifest.json").read_bytes())["files"]
  assert entry["sha256"] == runtime.digest(source)
  assert entry["path"] == "rust/bin/radarcan-dbc/sample.dbc"
  assert all((root / path).is_dir() for path in runtime.CWD)


def test_local_catalog_must_match_repository_model(tmp_path, monkeypatch):
  model = tmp_path / "openpilot/selfdrive/modeld/models/driver.onnx"
  model.parent.mkdir(parents=True)
  model.write_bytes(b"source")
  base = tmp_path / "inputs/driver-models"
  folder = base / "build"
  bundle = folder / "driver-1344x760"
  bundle.mkdir(parents=True)
  pipeline = {"sources": {"onnx": runtime.digest(model)}, "outputs": [], "metadata": {"output_slices": {}}}
  (bundle / "pipeline.json").write_text(json.dumps(pipeline))
  (folder / "index.json").write_text(json.dumps({"version": 1, "bundles": [{"camera": [1344, 760]}]}))
  generation = runtime.digest(folder / "index.json")
  folder.rename(base / generation)
  monkeypatch.setattr(runtime, "ROOT", tmp_path)
  monkeypatch.setattr(runtime, "LOCAL_CATALOGS", {"driver-models": ("driver", model.name, generation)})
  driver = tmp_path / "bin/driver-models"
  upstream = driver / "pinned"
  c3x = upstream / "driver-1928x1208"
  c3x.mkdir(parents=True)
  (c3x / "pipeline.json").write_text(json.dumps(pipeline))
  (c3x / "graph.json").write_text("{}")
  entry = {"kind": "driver", "camera": [1928, 1208], "directory": c3x.name,
           "graph_sha256": runtime.digest(c3x / "graph.json"), "pipeline_sha256": runtime.digest(c3x / "pipeline.json")}
  (upstream / "index.json").write_text(json.dumps({"version": 1, "bundles": [entry]}))
  pinned = runtime.digest(upstream / "index.json")
  upstream.rename(driver / pinned)
  monkeypatch.setattr(runtime, "C3X_DRIVER", pinned)
  runtime.local_models(tmp_path / "bin", None, tmp_path / "inputs", tmp_path / "cache")
  merged = json.loads((driver / "current.json").read_text())["generation"]
  index = runtime.checked(driver / merged / "index.json", merged)
  assert [b["camera"] for b in json.loads(index.read_text())["bundles"]] == [[1344, 760], [1928, 1208]]
  assert (driver / merged / c3x.name / "graph.json").is_file()
  assert not (driver / pinned).exists()
  model.write_bytes(b"changed")
  with pytest.raises(ValueError, match="SHA-256"):
    runtime.local_models(tmp_path / "other", None, tmp_path / "inputs", tmp_path / "cache")


def test_hud_and_cluster_reference_existing_assets():
  assets = runtime.ROOT / "openpilot/selfdrive/assets"
  for source in (runtime.ROOT / "rust/crates/ui-application/src").rglob("*.rs"):
    for name in re.findall(r'"((?:icons_mici|icons|images|fonts)/[A-Za-z0-9_./-]+[.](?:png|ttf))"', source.read_text()):
      assert (assets / name).is_file(), (source, name)
  script = (runtime.ROOT / "rust/tools/android/carrot-hud/package.sh").read_text()
  for name in re.findall(r"^  (openpilot/selfdrive/\S+)$", script, re.MULTILINE):
    assert (runtime.ROOT / name).is_file(), name


def test_rust_messaging_catalog_matches_python():
  services = runpy.run_path(str(runtime.ROOT / "openpilot/cereal/services.py"))["SERVICE_LIST"]
  catalog = (runtime.ROOT / "rust/crates/messaging/src/services_generated.rs").read_text()
  rows = re.findall(r'Service \{\s+name: "(\w+)",(.*?)\n    \}', catalog, re.DOTALL)
  assert [name for name, _ in rows] == list(services)
  for name, row in rows:
    service = services[name]
    decimation = "None" if service.decimation is None else f"Some({int(service.decimation)})"
    bounds = "None" if service.frequency_range is None else f"Some({service.frequency_range})"
    assert f"should_log: {str(service.should_log).lower()}," in row, name
    assert f"frequency: {service.frequency}," in row, name
    assert f"decimation: {decimation}," in row, name
    assert f"queue_size: {int(service.queue_size)}," in row, name
    assert f"frequency_range: {bounds}," in row, name


def test_scarab_copies_only_pinned_worker_assets(tmp_path, monkeypatch):
  source = tmp_path / "worker"
  source.mkdir()
  weights = source / "weights.bin"
  kernel = source / "kernel-0.bin"
  weights.write_bytes(b"weights")
  kernel.write_bytes(b"kernel")
  graph = source / "graph.json"
  graph.write_text(json.dumps({"weights_sha256": runtime.digest(weights),
                               "kernels": [{"binary_sha256": runtime.digest(kernel)}]}))
  (source / "unrelated").write_bytes(b"not a runtime dependency")
  monkeypatch.setattr(runtime, "SCARAB_GRAPH", runtime.digest(graph))

  def package(name):
    target = tmp_path / name
    target.mkdir()
    runtime.scarab(target, source)
    return target / "driving-models-scarab"

  assert sorted(p.name for p in package("good").iterdir()) == ["graph.json", "kernel-0.bin", "weights.bin"]
  for path in (graph, kernel, weights):
    original = path.read_bytes()
    path.write_bytes(original + b"!")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
      package(path.name)
    path.write_bytes(original)
  kernel.unlink()
  kernel.symlink_to(weights)
  with pytest.raises(ValueError, match="invalid Scarab"):
    package("link")


def test_c4_x264_includes_verified_library_and_notice(tmp_path, monkeypatch):
  usr = tmp_path / "usr"
  bins = tmp_path / "bin"
  files = {}
  for target, (name, _) in runtime.X264_FILES.items():
    path = usr / name
    path.parent.mkdir(parents=True)
    path.write_bytes(name.encode())
    files[target] = name, runtime.digest(path)
  monkeypatch.setattr(runtime, "X264_FILES", files)
  runtime.package_x264(bins, usr)
  assert {str(p.relative_to(bins)) for p in bins.rglob("*") if p.is_file()} == {"lib/libx264.so.164", "licenses/x264/copyright"}
  for target, (name, _) in files.items():
    assert (bins / target).read_bytes() == name.encode()
  library = usr / files["lib/libx264.so.164"][0]
  library.write_bytes(b"wrong build")
  with pytest.raises(ValueError, match="SHA-256 mismatch"):
    runtime.package_x264(tmp_path / "mismatch", usr)
  library.unlink()
  with pytest.raises(ValueError, match="libx264-164"):
    runtime.package_x264(tmp_path / "missing", usr)


def test_full_entrypoints_are_explicit_and_do_not_run_the_checkout(tmp_path):
  import os
  import subprocess

  root = tmp_path / "standalone runtime"
  directory = root / "rust/bin"
  directory.mkdir(parents=True)
  launcher = directory / "openpilot-launch"
  launcher.write_text('#!/bin/sh\nif [ "$#" = 2 ] && [ "$USBGPU_NATIVE_WORKER" != 1 ]; then exit 1; fi\nprintf "%s\\n" "$@"\n')
  launcher.chmod(0o755)
  runtime.entrypoints(root)
  for name in runtime.ENTRYPOINTS:
    entry = root / name

    def invoke(*args, mode="full", entry=entry):
      env = dict(os.environ, SSIKSSIK_RUST=mode, USBGPU_NATIVE_WORKER="0")
      return subprocess.run([entry, *args], cwd=tmp_path, env=env, capture_output=True, text=True)

    manifest = root / "rust/runtime-manifest.json"
    assert invoke().returncode == 1
    manifest.write_text("{}")
    assert invoke(mode="estimators").returncode == 2
    assert invoke(mode="").returncode == 2
    assert invoke("--root", "/").returncode == 2
    assert invoke("--check-services", mode="").stdout.splitlines() == ["--root", str(root), "--check-services"]
    assert invoke().stdout.splitlines() == ["--root", str(root)]
    marker = root / "rust/.device-built"
    marker.touch()
    assert invoke().returncode == 1
    assert invoke("--check-services").returncode == 1
    marker.unlink()
    manifest.unlink()
  with pytest.raises(FileExistsError):
    runtime.entrypoints(root)


def test_standalone_contract_rejects_wrong_process_modes(tmp_path):
  manager = runtime.manager
  binaries = tmp_path / "rust/bin"
  commands = manager.full_commands(tmp_path, binaries)
  assert len(commands) == 36
  for name, argv in commands.items():
    with pytest.raises(ValueError, match="expected"):
      manager.check_full_entry({"name": name}, argv + ["--unexpected"], argv, tmp_path)
  entry = {"name": "manage_athenad", "cwd": str(tmp_path), "pid_key": None}
  with pytest.raises(ValueError, match="persistence"):
    manager.check_full_entry(entry, commands["manage_athenad"], commands["manage_athenad"], tmp_path)
  entry = {"name": "_pandad", "cwd": str(tmp_path / "openpilot/selfdrive/pandad"), "enabled": True, "pid_key": None}
  with pytest.raises(ValueError, match="independently"):
    manager.check_full_entry(entry, commands["_pandad"], commands["_pandad"], tmp_path)
  entry = {"name": "encoderd", "cwd": str(tmp_path), "pid_key": None}
  with pytest.raises(ValueError, match="working directory"):
    manager.check_full_entry(entry, commands["encoderd"], commands["encoderd"], tmp_path)


def test_optional_assets_keep_selected_model_and_validate_even_when_not_selected(tmp_path, monkeypatch):
  monkeypatch.delenv("SSIKSSIK_SCARAB_DIR", raising=False)
  monkeypatch.delenv("SSIKSSIK_FONT_ATLAS_DIR", raising=False)
  root = tmp_path / "runtime"
  seen = []
  monkeypatch.setattr(runtime, "scarab", lambda target, src: seen.append((target, src)))
  runtime.optional_assets(root, tmp_path, "cd210")
  assert not seen
  (tmp_path / "scarab").mkdir()
  runtime.optional_assets(root, tmp_path, "cd210")
  assert seen == [(root / "rust/bin", tmp_path / "scarab")]
  assert not (root / "rust/bin/ssikssik-internal-model.json").exists()
  monkeypatch.setenv("SSIKSSIK_FONT_ATLAS_DIR", str(tmp_path / "absent"))
  with pytest.raises(ValueError, match="invalid font"):
    runtime.optional_assets(root, tmp_path, "cd210")


def test_precompiled_fonts_reject_corruption_links_and_partial_sets(tmp_path, monkeypatch):
  pins = runtime.PINS / "ssikssik-fonts.sha256"
  names = [line.split()[1] for line in pins.read_text().splitlines()]
  assert len(names) == 16
  for name in names:
    (tmp_path / name).write_text(name)
  fake = tmp_path / pins.name
  fake.write_text("".join(f"{runtime.digest(tmp_path / name)}  {name}\n" for name in names))
  monkeypatch.setattr(runtime, "PINS", tmp_path)
  root = tmp_path / "runtime"
  runtime.font_atlases(root, tmp_path)
  dest = root / "openpilot/selfdrive/assets/fonts"
  assert sorted(p.name for p in dest.iterdir()) == sorted(names)
  broken = tmp_path / names[-1]
  broken.write_bytes(b"corrupt")
  with pytest.raises(ValueError, match="SHA-256"):
    runtime.font_atlases(tmp_path / "bad", tmp_path)
  assert not (tmp_path / "bad").exists()
  broken.unlink()
  broken.symlink_to(dest / broken.name)
  with pytest.raises(ValueError, match="invalid font"):
    runtime.font_atlases(tmp_path / "bad", tmp_path)
  fake.write_text(fake.read_text().splitlines()[0])
  with pytest.raises(ValueError, match="incomplete"):
    runtime.font_atlases(tmp_path / "bad", tmp_path)


def test_panel_keeps_requested_level_separate_from_zero_readback(tmp_path):
  from rust.tools.ssikssik_panel import describe, sample
  panel = tmp_path / "class/backlight/panel0-backlight"
  panel.mkdir(parents=True)
  assert describe(sample(tmp_path))["power_state"] == "unknown"
  for name, value in (("bl_power", 0), ("brightness", 165), ("actual_brightness", 0), ("max_brightness", 255)):
    (panel / name).write_text(str(value))
  status = tmp_path / "kernel/debug/dri/0/crtc109/status"
  status.parent.mkdir(parents=True)
  status.write_text("total_framecount: 620\n")
  current = sample(tmp_path)
  older = dict(current, uptime_s=current["uptime_s"] - 1, frames={"crtc109": 600})
  result = describe(current, older)
  assert result["power_state"] == "unblank" and result["zero_readback_with_request"]
  assert result["brightness"] == 165 and result["actual_brightness"] == 0
  assert result["frames_per_second"] == {"crtc109": 20}
  (panel / "bl_power").write_text("4")
  status.write_text("total_framecount:1")
  result = describe(sample(tmp_path), current)
  assert result["power_state"] == "powerdown" and not result["zero_readback_with_request"]
  assert result["frames_per_second"] == {}


@pytest.mark.parametrize(("name", "data"), [
  ("optional.py", b""),
  ("module.pyc", b""),
  ("run", b"#!/usr/bin/env python3\n"),
  ("plugin.so", b"\x7fELF" + bytes(248) + b"libpython3.12.so"),
  ("helper", b"\x7fELF" + bytes(5000) + b"libpython3.so"),
])
def test_optional_python_dependency_rejected(tmp_path, name, data):
  (tmp_path / name).write_bytes(data)
  with pytest.raises(ValueError, match="Python"):
    runtime.check_native_files(tmp_path, [{"path": name}])


def test_documentation_and_shell_mentioning_python_are_not_interpreters(tmp_path):
  (tmp_path / "launch").write_bytes(b"#!/bin/sh\n# no python\n")
  (tmp_path / "guide.md").write_text("libpython")
  runtime.check_native_files(tmp_path, [{"path": "launch"}, {"path": "guide.md"}])


@pytest.fixture
def optional_bundle(tmp_path, monkeypatch):
  monkeypatch.setattr(runtime, "ROOT", tmp_path)
  pins = tmp_path / "rust/crates/ssikssik-man/geos-aarch64.json"
  pins.parent.mkdir(parents=True)
  bin_dir = tmp_path / "rust/bin"
  brotli, geos = bin_dir / "brotli", bin_dir / "carrot-geos"
  brotli.mkdir(parents=True)
  geos.mkdir()

  def library(folder, name):
    path = folder / name
    path.write_bytes(b"\x7fELF\x02\x01" + bytes(10) + b"\x03\x00\xb7\x00" + name.encode())
    return runtime.digest(path)

  files = {name: library(brotli, name) for name in ("libbrotlienc.so.1", "libbrotlidec.so.1", "libbrotlicommon.so.1")}
  (brotli / "manifest.json").write_text(json.dumps({
    "abi_version": 1, "target": "aarch64-unknown-linux-gnu", "brotli_version": 16781312, "files": files,
  }))
  libraries = [{"name": name, "sha256": library(geos, name)} for name in ("libgeos.so", "libgeos_c.so")]
  pins.write_text(json.dumps({"schemaVersion": 1, "geosVersion": "test", "architecture": "aarch64", "libraries": libraries}))
  (geos / "manifest.json").write_bytes(pins.read_bytes())
  assert len(runtime._optional_libraries(bin_dir)) == 5
  return bin_dir


@pytest.mark.parametrize(("directory", "fault"), [
  ("brotli", "partial"), ("brotli", "version"), ("brotli", "target"), ("brotli", "symlink"), ("brotli", "elf"),
  ("carrot-geos", "partial"), ("carrot-geos", "duplicate"), ("carrot-geos", "repinned"),
])
def test_optional_library_contract(optional_bundle, directory, fault):
  folder = optional_bundle / directory
  manifest = folder / "manifest.json"
  data = json.loads(manifest.read_text())
  if fault == "partial":
    if directory == "brotli":
      data["files"].pop("libbrotlidec.so.1")
    else:
      data["libraries"].pop()
  elif fault == "version":
    data["brotli_version"] = 2 << 24
  elif fault == "target":
    data["target"] = "x86_64-unknown-linux-gnu"
  elif fault == "symlink":
    path = folder / "libbrotlidec.so.1"
    path.symlink_to(path.rename(folder / "copy"))
  elif fault == "elf":
    path = folder / "libbrotlidec.so.1"
    path.write_bytes(b"wrong architecture")
    data["files"][path.name] = runtime.digest(path)
  elif fault == "duplicate":
    data["libraries"].append(data["libraries"][0])
  elif fault == "repinned":
    path = folder / data["libraries"][0]["name"]
    path.write_bytes(b"changed")
    data["libraries"][0]["sha256"] = runtime.digest(path)
  manifest.write_text(json.dumps(data))
  with pytest.raises(ValueError, match="Brotli|GEOS"):
    runtime._optional_libraries(optional_bundle)


@pytest.mark.parametrize("deps", ["libpython3.so => /lib/libpython3.so", "libm.so => /sdk/libm.so"])
def test_optional_library_indirect_dependencies(tmp_path, deps):
  with pytest.raises(ValueError, match="Python|SDK"):
    runtime._check_dependencies(tmp_path, "optional.so", deps)
