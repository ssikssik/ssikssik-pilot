"""Build an isolated ARM64 runtime tree. Never activate it or run a vehicle service."""
import argparse
import hashlib
import http.client
import json
import os
import re
import runpy
import shutil
import socket
import subprocess
import sys
import tarfile
import tempfile
import time
from contextlib import closing
from pathlib import Path

if __package__:
  from . import ssikssik_fonts, ssikssik_manager as manager
else:
  import ssikssik_fonts
  import ssikssik_manager as manager

ROOT = manager.ROOT
PINS = ROOT / "rust/ci/runtime"
FIRMWARE = ("panda.bin.signed", "panda_h7.bin.signed", "panda_tesla_wake.bin.signed", "panda_h7_tesla_wake.bin.signed",
            "bootstub.panda.bin", "bootstub.panda_h7.bin")
# The upstream driver and DTR6 catalogs were compiled from different ONNX files.
# Index hashes cover descriptors, graphs and (via the graphs) kernels and weights.
LOCAL_CATALOGS = {
  "driver-models": ("driver", "dmonitoring_model.onnx", "bc7a93a9b2a6b1cebe98fc31dda25ee65496f9eaf37dcde580def0e4d823818c"),
  "driving-models-k-model": ("driving", "k-model.onnx", "7b9aa94e18a049c9439390d3ae13f4ff2d6f43aaef989fd44c586d63547aa32f"),
  "driving-models-dtr6": ("driving", "driving_dtr6.onnx", "b8fcc5702669ad8ed7aa697cd8feb0615fd197cfc703f6bfa7395d009cb51afe"),
}
CWD = ("openpilot/system/camerad", "openpilot/cereal/messaging", "openpilot/system/loggerd", "openpilot/selfdrive/pandad", "openpilot/system/ui")
# Only tracked runtime data. In particular, don't snapshot a checkout, local model cache, build outputs or Params.
SOURCE_DATA = (
  "LICENSE", "RELEASES.md", "openpilot/common/version.h", "openpilot/system/hardware/tici/agnos*.json",
  "tools/agnos/c4_bluetooth/agnos-bt2.json", "openpilot/selfdrive/selfdrived/alerts_offroad.json",
  "openpilot/selfdrive/assets", "openpilot/selfdrive/ui/translations", "openpilot/selfdrive/modeld/model_catalog",
  "openpilot/selfdrive/modeld/parallax/reality/view.bin",
  "openpilot/selfdrive/ssikssik_settings.json",
  "openpilot/selfdrive/ssikssik/cluster/assets", "openpilot/selfdrive/ssikssik/web",
  "openpilot/selfdrive/ssikssik/lane_type/assets", "openpilot/selfdrive/ssikssik/xiaoge/assets",
  "openpilot/selfdrive/ssikssik/xiaoge/v_asm_web.html", "opendbc_repo/opendbc/car/torque_data", "opendbc_repo/opendbc/dbc/*.dbc",
)


def digest(path):
  with path.open("rb") as stream:
    if not path.is_file() or path.stat().st_size == 0 or stream.read(42) == b"version https://git-lfs.github.com/spec/v1":
      raise ValueError(f"missing data or Git LFS pointer: {path}")
    stream.seek(0)
    return hashlib.file_digest(stream, "sha256").hexdigest()


def checked(path, expected):
  if digest(path) != expected:
    raise ValueError(f"SHA-256 mismatch: {path}")
  return path


def inputs(base, local, cache, pins):
  # Never trust a MANIFEST downloaded alongside its payload.
  parts = {"assets": [], "cheddar": []}
  for line in pins.read_text().splitlines():
    expected, name = line.split()
    group = name.split(".")[0]
    if group not in parts or name != f"{group}.tar.zst.{len(parts[group]):03d}" or not re.fullmatch("[0-9a-f]{64}", expected):
      raise ValueError(f"invalid or unordered runtime part: {name}")
    path = local / name
    if not path.exists():
      path = cache / name
      if not path.exists():
        cache.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=cache) as tmp:
          subprocess.run(["curl", "--proto", "=https", "--proto-redir", "=https", "-fLsS", "--retry", "2", f"{base}/{name}"],
                         stdout=tmp, check=True)
          checked(Path(tmp.name), expected)
          try:
            os.link(tmp.name, path)
          except FileExistsError:
            pass  # A concurrent build published this part. Check its bytes below.
    parts[group].append(checked(path, expected))
  if not all(parts.values()):
    raise ValueError("missing runtime archive")
  return parts


# The pinned upstream driver catalog includes a native C3X graph. Keep only
# that resolution alongside the fork's C4 graph, never its default pointer.
C3X_DRIVER = "6b89e09d5acbbe4a6cccdcee278da87e8d0251120d017352d7c8f9379f05e07a"


def extract(stream, root):
  # The upstream bundle also carries its own older Panda firmware, startup
  # binaries and carrot/ assets. Only take companions under rust/bin.
  with tarfile.open(fileobj=stream, mode="r|", bufsize=1024 * 1024) as archive:
    for member in archive:
      path = Path(member.name)
      if path.is_absolute() or ".." in path.parts:
        raise ValueError(f"invalid archive path: {path}")
      if not path.is_relative_to("rust/bin") or member.isdir() or path.name.startswith("openpilot-"):
        continue
      driver = Path("rust/bin/driver-models")
      if path.is_relative_to(driver) and path != driver / C3X_DRIVER / "index.json" and not path.is_relative_to(
          driver / C3X_DRIVER / "driver-1928x1208"):
        continue
      if member.issym():
        if path.parent != Path("rust/bin/lib") or Path(member.linkname).name != member.linkname or member.linkname in ("", ".."):
          raise ValueError(f"unexpected library link: {path}")
      elif not member.isfile():
        raise ValueError(f"unexpected archive member: {path}")
      archive.extract(member, path=root, filter="data")


def unpack(parts, root):
  with subprocess.Popen(["cat", *parts], stdout=subprocess.PIPE) as cat:
    with subprocess.Popen(["zstd", "-dc"], stdin=cat.stdout, stdout=subprocess.PIPE) as zstd:
      cat.stdout.close()
      with zstd.stdout as stream:
        extract(stream, root)
        while stream.read(1024 * 1024):
          pass
      if zstd.wait() or cat.wait():
        raise ValueError(f"incomplete archive: {parts[0]}")


def compile_model(release, output, kind, model):
  library = Path(os.environ.get("QCOM_LIBRARY", "/usr/lib/aarch64-linux-gnu/libllvm-qcom.so"))
  if not library.is_file():
    raise FileNotFoundError(f"set QCOM_LIBRARY or supply a verified {output.name} catalog")
  compiler = release / "offline-qcom-compile"
  if kind == "driving":
    # Reuse the fork's contract checks in a fresh process. tinygrad numbers kernel
    # names across builds, so sharing the driver export would change their hashes.
    subprocess.run([sys.executable, ROOT / "rust/tools/ssikssik_model_contracts.py", "--compiler", compiler,
                    "--library", library, "--output", output.parent, "--model", output.name.removeprefix("driving-models-")], check=True)
    return

  from model_export.offline_compiler import CompilerCommand, OfflineQcomCompiler
  from model_export.offline_pipeline import OfflinePipelineSpec
  from model_export.offline_publish import publish

  backend = OfflineQcomCompiler(CompilerCommand((str(compiler), "--library", str(library.resolve())), 60))
  publish(output, [OfflinePipelineSpec(kind, model, digest(model), (1344, 760))], backend)


# Ubuntu 24.04 ARM64 libx264-164 2:0.164.3108+git31e19f9-1. The build
# host provides it transitively, but the C4 image does not.
X264_FILES = {
  "lib/libx264.so.164": ("lib/aarch64-linux-gnu/libx264.so.164", "86f6821f969333395981f782145b102821462f635d9913903b4c7bd27850b491"),
  "licenses/x264/copyright": ("share/doc/libx264-164/copyright", "b8b4d68a602bf580d47237c3119e52ac7a70121de39fb365ca28a63b3a200655"),
}


def egpu_models(bin_dir):
  for pins, source in (("egpu-test.sha256", Path(os.environ["SSIKSSIK_EGPU_FIXTURES"])),
                       ("ssikssik-egpu.sha256", PINS / "usbgpu-models")):
    for line in (PINS / pins).read_text(encoding="ascii").splitlines():
      expected, name = line.split()
      dest = bin_dir / "usbgpu-assets/models" / name
      dest.parent.mkdir(parents=True, exist_ok=True)
      shutil.copyfile(checked(source / name, expected), dest)
      dest.chmod(0o644)


def package_x264(bin_dir, usr=Path("/usr")):
  for target, (name, expected) in X264_FILES.items():
    source = usr / name
    if not source.is_file():
      raise ValueError(f"missing ARM64 libx264-164 package file: {source}")
    dest = bin_dir / target
    dest.parent.mkdir(parents=True, exist_ok=True)
    with source.open("rb") as src, dest.open("xb") as dst:
      shutil.copyfileobj(src, dst)
    checked(dest, expected)


SCARAB_GRAPH = "e8151dfd7ae49771f58720cd330b573f065f60e884d36b50cc7d4e91fa5e6481"


def scarab(bin_dir, source):
  """Package only the pinned C4 worker graph, never the surrounding cache."""
  target = bin_dir / "driving-models-scarab"
  target.mkdir()

  def copy(name, expected):
    path = source / name
    if path.is_symlink() or not path.is_file():
      raise ValueError(f"missing or invalid Scarab asset: {path}")
    shutil.copyfile(path, target / name)
    return checked(target / name, expected)

  graph = json.loads(copy("graph.json", SCARAB_GRAPH).read_bytes())
  copy("weights.bin", graph["weights_sha256"])
  for i, kernel in enumerate(graph["kernels"]):
    copy(f"kernel-{i}.bin", kernel["binary_sha256"])


def include_c3x_driver(target, generation):
  upstream = target / C3X_DRIVER
  current = target / generation
  source = json.loads(checked(upstream / "index.json", C3X_DRIVER).read_bytes())
  index = json.loads(checked(current / "index.json", generation).read_bytes())
  entry, = [item for item in source["bundles"] if item["camera"] == [1928, 1208]]
  if entry["directory"] != "driver-1928x1208" or entry["kind"] != "driver":
    raise ValueError("unexpected C3X driver bundle")
  bundle = upstream / entry["directory"]
  checked(bundle / "graph.json", entry["graph_sha256"])
  pipeline = json.loads(checked(bundle / "pipeline.json", entry["pipeline_sha256"]).read_bytes())
  c4 = json.loads((current / "driver-1344x760/pipeline.json").read_bytes())
  if pipeline["outputs"] != c4["outputs"] or pipeline["metadata"]["output_slices"] != c4["metadata"]["output_slices"]:
    raise ValueError("incompatible C3X driver outputs")
  bundle.rename(current / entry["directory"])
  (upstream / "index.json").unlink()
  upstream.rmdir()
  index["bundles"].append(entry)
  (current / "index.json").write_text(json.dumps(index, sort_keys=True, indent=2) + "\n")
  merged = digest(current / "index.json")
  current.rename(target / merged)
  (target / "current.json").write_text(json.dumps({"generation": merged, "version": 1}) + "\n")


def local_models(bin_dir, release, local, cache):
  for name, (kind, filename, generation) in LOCAL_CATALOGS.items():
    model = ROOT / "openpilot/selfdrive/modeld/models" / filename
    source = local / name if (local / name / generation).is_dir() else cache / name
    if not (source / generation).exists():
      compile_model(release, source, kind, model)
      if not (source / generation).is_dir():
        raise ValueError(f"{name} export differs from the verified catalog {generation}")
    folder = source / generation
    target = bin_dir / name
    shutil.copytree(folder, target / generation, symlinks=True)
    checked(target / generation / "index.json", generation)
    (target / "current.json").write_text(json.dumps({"generation": generation, "version": 1}) + "\n")
    pipeline = json.loads((target / generation / f"{kind}-1344x760/pipeline.json").read_text())
    checked(model, pipeline["sources"]["onnx"])
    if name == "driver-models":
      include_c3x_driver(target, generation)


def firmware(root, scratch):
  # Use the project's standard development build, in a fresh object directory.
  # Never reuse a board image from a different safety source tree.
  source = ROOT / "panda"
  panda = scratch / "panda"
  panda.mkdir()
  for name in ("SConstruct", "SConscript", "firmware_version.py"):
    shutil.copyfile(source / name, panda / name)
  for name in ("board", "crypto"):
    shutil.copytree(source / name, panda / name, ignore=shutil.ignore_patterns("obj", "__pycache__", "*.o", "*.os", "*.elf", "*.bin", "*.signed"))
  (panda / "certs").symlink_to(source / "certs", target_is_directory=True)
  (scratch / "opendbc").symlink_to(ROOT / "opendbc_repo/opendbc", target_is_directory=True)
  obj = Path("board/obj")
  (panda / obj).mkdir()
  env = {k: v for k, v in os.environ.items() if k not in ("CERT", "RELEASE", "DEBUG", "ENABLE_SPI", "SCONSFLAGS")}
  subprocess.run(["scons", "-s", "--minimal", "-j4", *(obj / name for name in FIRMWARE)], cwd=panda, env=env, check=True)
  version = runpy.run_path(str(source / "firmware_version.py"))["firmware_source_version"](source, ROOT / "opendbc_repo/opendbc/safety")
  expected = f"DEV-{version}-DEBUG".encode()
  destination = root / "panda" / obj
  destination.mkdir(parents=True)
  for name in FIRMWARE:
    data = (panda / obj / name).read_bytes()
    if expected not in data or (name.endswith(".signed") and int.from_bytes(data[:4], "little") + 128 != len(data)):
      raise ValueError(f"incorrect firmware build: {name}")
    (destination / name).write_bytes(data)
  print(f"Panda development firmware: {version}, {len(FIRMWARE)} images")


def git(*args):
  return subprocess.check_output(["git", *args], cwd=ROOT, text=True).rstrip("\n")


def font_atlases(root, source):
  # Only accept the complete, reviewed set. BMFont descriptors contain image
  # paths, so never trust an index shipped alongside the generated cache.
  pins = (PINS / "ssikssik-fonts.sha256").read_text().splitlines()
  entries = {name: sha for sha, name in (line.split() for line in pins)}
  expected = {f"{face}.{ext}" for face in ssikssik_fonts.NAMES for ext in ("fnt", "png")}
  if entries.keys() != expected or len(pins) != len(expected):
    raise ValueError("incomplete font pins")
  dest = root / "openpilot/selfdrive/assets/fonts"
  files = []
  for name, sha in entries.items():
    path = source / name
    if source.is_symlink() or path.is_symlink() or not path.is_file():
      raise ValueError(f"invalid font atlas: {path}")
    files.append((checked(path, sha), dest / name, sha))
  dest.mkdir(parents=True, exist_ok=True)
  for path, target, sha in files:
    with path.open("rb") as src, target.open("xb") as out:
      shutil.copyfileobj(src, out)
    checked(target, sha)


def optional_assets(root, local, model):
  fonts = Path(os.environ.get("SSIKSSIK_FONT_ATLAS_DIR") or local / "font-atlas")
  if os.environ.get("SSIKSSIK_FONT_ATLAS_DIR") or fonts.exists():
    font_atlases(root, fonts)
  graph = Path(os.environ.get("SSIKSSIK_SCARAB_DIR") or local / "scarab")
  if model == "scarab" or os.environ.get("SSIKSSIK_SCARAB_DIR") or graph.exists():
    scarab(root / "rust/bin", graph)


def copy_source(root):
  for name in CWD:
    (root / name).mkdir(parents=True, exist_ok=True)
  for entry in git("ls-files", "-z", "--", *SOURCE_DATA).split("\0"):
    path = Path(entry)
    if not entry or "tests" in path.parts or path.name.startswith(".") or path.suffix in (".py", ".mjs"):
      continue
    if path.suffix == ".dbc":
      if path.parent != Path("opendbc_repo/opendbc/dbc"):
        continue
      target = root / "rust/bin/radarcan-dbc" / path.name
    elif path.is_relative_to("opendbc_repo"):
      target = root / path.relative_to("opendbc_repo")
    else:
      target = root / path
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(ROOT / path, target)


ENTRYPOINTS = ("launch_openpilot.sh", "launch_chffrplus.sh")


def entrypoints(root):
  # These live only in the standalone tree. Never overwrite a checkout launcher.
  for name in ENTRYPOINTS:
    dest = root / name
    with dest.open("xb") as out:
      out.write((ROOT / "rust/tools/ssikssik_launch.sh").read_bytes())
    dest.chmod(0o755)


def metadata(root, commit):
  version = (root / "openpilot/common/version.h").read_text().split('"')[1]
  notes = (root / "RELEASES.md").read_text().split("\n\n", 1)[0]
  details = {"version": version, "git_commit": commit, "git_commit_date": git("show", "-s", "--format=%cI", commit),
             "git_origin": "https://github.com/ssikssik/ssikssik-pilot", "build_style": "ssikssik-rust", "release_notes": notes}
  (root / "build.json").write_text(json.dumps({"channel": git("branch", "--show-current") or "detached", "openpilot": details}) + "\n")


def boot_check_order(root: Path, entries: list[dict]) -> list[dict]:
  """Start large hashes early. Keep path locality for the many small files."""
  def priority(entry):
    size = (root / entry["path"]).stat().st_size
    return -size if size >= 16 * 1024 * 1024 else 0

  # Stable sort on a copy: bundle fingerprints still use the original path order.
  return sorted(entries, key=priority)


def manifest(root, commit):
  artifacts = []
  for path in sorted(root.rglob("*")):
    if path.is_symlink() and (not path.resolve().is_relative_to(root) or not path.is_file()):
      raise ValueError(f"invalid runtime link: {path}")
    if path.is_file():
      artifacts.append({"path": str(path.relative_to(root)), "sha256": digest(path), "executable": bool(path.stat().st_mode & 0o111)})
  data = {"schema": 1, "source_commit": commit, "agnos_version": "20.8", "files": boot_check_order(root, artifacts)}
  output = root / "rust/runtime-manifest.json"
  output.write_text(json.dumps(data, separators=(",", ":")) + "\n")
  return digest(output)


def check_native_files(root, artifacts):
  # Include optional helpers, even when their manager predicates are false.
  for entry in artifacts:
    path = root / entry["path"]
    if path.suffix.lower() in (".py", ".pyc", ".pyo", ".pyz") or path.name.lower().startswith("libpython"):
      raise ValueError(f"Python artifact in standalone package: {path}")
    with path.open("rb") as stream:
      header = stream.read(256)
      if header.startswith(b"#!") and b"python" in header.split(b"\n", 1)[0].lower():
        raise ValueError(f"Python interpreter in standalone package: {path}")
      if header.startswith(b"\x7fELF"):
        # Scan ELF helpers and plugins too, including libraries opened via dlopen.
        chunk = header
        while chunk:
          if b"libpython" in chunk:
            raise ValueError(f"Python library reference in standalone package: {path}")
          more = stream.read(1024 * 1024)
          if not more:
            break
          chunk = chunk[-8:] + more


def _optional_libraries(bin_dir):
  # Match carrot-server's QR bundle contract and carrot-man's compiled ARM64 pins.
  brotli = bin_dir / "brotli"
  path = brotli / "manifest.json"
  if path.is_symlink() or path.stat().st_size > 65536:
    raise ValueError("invalid Brotli manifest")
  data = json.loads(path.read_bytes())
  names = {"libbrotlienc.so.1", "libbrotlidec.so.1", "libbrotlicommon.so.1"}
  if (not isinstance(data, dict) or data.keys() != {"abi_version", "target", "brotli_version", "files"}
      or type(data["abi_version"]) is not int or data["abi_version"] != 1 or data["target"] != "aarch64-unknown-linux-gnu"
      or type(data["brotli_version"]) is not int or data["brotli_version"] >> 24 != 1
      or not isinstance(data["files"], dict) or data["files"].keys() != names):
    raise ValueError("invalid Brotli manifest")
  libraries = []
  for name, expected in data["files"].items():
    path = brotli / name
    if path.is_symlink() or path.stat().st_size > 16 * 1024 * 1024:
      raise ValueError(f"invalid Brotli library: {path}")
    with path.open("rb") as stream:
      header = stream.read(20)
    if header[:6] != b"\x7fELF\x02\x01" or header[16:20] != b"\x03\x00\xb7\x00":
      raise ValueError(f"invalid Brotli ARM64 ELF: {path}")
    libraries.append(checked(path, expected))

  geos = bin_dir / "carrot-geos"
  pins = json.loads((ROOT / "rust/crates/ssikssik-man/geos-aarch64.json").read_bytes())
  data = json.loads((geos / "manifest.json").read_bytes())
  if (not isinstance(data, dict) or type(data.get("schemaVersion")) is not int
      or any(data.get(k) != pins[k] for k in ("schemaVersion", "architecture", "geosVersion"))
      or not isinstance(data.get("libraries"), list) or len(data["libraries"]) != len(pins["libraries"])
      or any(lib not in data["libraries"] for lib in pins["libraries"])):
    raise ValueError("invalid GEOS manifest")
  for lib in pins["libraries"]:
    libraries.append(checked(geos / lib["name"], lib["sha256"]))
  return libraries


def _check_dependencies(bin_dir, name, deps):
  if "libpython" in deps:
    raise ValueError(f"Python dependency in standalone runtime: {name}")
  if "/sdk/" in deps:
    raise ValueError(f"build SDK leaked into runtime dependencies: {name}")
  if "libx264.so.164 =>" in deps and f"libx264.so.164 => {bin_dir}/lib/libx264.so.164 " not in deps:
    raise ValueError(f"host libx264 leaked into runtime dependencies: {name}")


def verify(root, release):
  bin_dir = root / "rust/bin"
  for target, (_, expected) in X264_FILES.items():
    checked(bin_dir / target, expected)
  if (root / "rust/.device-built").exists():
    raise ValueError("a standalone runtime must use the package manifest")
  # Verify with the build host's launcher before loading libraries from the package.
  subprocess.run([release / "openpilot-launch", "--verify-package", "--root", root], env=dict(os.environ, LD_LIBRARY_PATH=""), check=True)
  data = json.loads((root / "rust/runtime-manifest.json").read_text())
  check_native_files(root, data["files"])
  libraries = _optional_libraries(bin_dir)
  expected = digest(ROOT / "rust/tools/ssikssik_launch.sh")
  for name in ENTRYPOINTS:
    checked(root / name, expected)
  subprocess.run([root / ENTRYPOINTS[0], "--check-services"], check=True, env=dict(os.environ, LD_LIBRARY_PATH=""))
  print(f"{len(data['files'])} packaged files verified for {data['source_commit']}")
  env = dict(os.environ, LD_LIBRARY_PATH=str(bin_dir / "lib"))
  subprocess.run([release / "examples/ssikssik_runtime", root], env=env, check=True)
  loader = "/lib/ld-linux-aarch64.so.1"
  for name in sorted(manager.binary_names() | {"ffmpeg", "ffprobe", "openssl"}):
    deps = subprocess.check_output([loader, "--list", bin_dir / name], env=env, text=True)
    _check_dependencies(bin_dir, name, deps)
  for path in libraries:
    deps = subprocess.check_output([loader, "--library-path", path.parent, "--list", path], env=env, text=True)
    _check_dependencies(bin_dir, path.name, deps)
  for name, flag in (("ffmpeg", "-version"), ("ffprobe", "-version"), ("openssl", "version")):
    subprocess.run([bin_dir / name, flag], env=env, check=True, stdout=subprocess.DEVNULL)
  print("ARM64 dependencies, Brotli, GEOS and media tools verified")
  manager.check(release, package=root)


def build(release, model, base):
  store = Path(os.environ["OPENPILOT_BUILD_STORE"])
  local = Path(os.environ.get("SSIKSSIK_RUNTIME_INPUTS", ROOT / "device-inputs"))
  parts = inputs(base, local, store / "runtime-inputs", PINS / "ssikssik-assets.sha256")
  commit = git("rev-parse", "--verify", "HEAD")
  output = Path(os.environ["CARGO_TARGET_DIR"]).resolve() / "ssikssik-runtimes"
  output.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=output, prefix=".stage-") as scratch:
    root = Path(scratch) / "root"
    root.mkdir()
    firmware(root, Path(scratch))
    for group in parts.values():
      unpack(group, root)
    copy_source(root)
    bin_dir = root / "rust/bin"
    package_x264(bin_dir)
    local_models(bin_dir, release, local, store / "ssikssik-models")
    optional_assets(root, local, model)
    egpu_models(bin_dir)
    for name in sorted(manager.binary_names()):
      shutil.copy(release / name, bin_dir / name)
    (bin_dir / "ssikssik-internal-model.json").write_text(json.dumps({"selected": model}) + "\n")
    entrypoints(root)
    metadata(root, commit)
    identity = manifest(root, commit)
    dest = output / f"{commit[:12]}-{model}-{identity[:16]}"
    if dest.exists():
      if dest.is_symlink():
        raise ValueError(f"unexpected runtime link: {dest}")
      checked(dest / "rust/runtime-manifest.json", identity)
      verify(dest, release)
    else:
      verify(root, release)
      root.rename(dest)
    return dest


def check_web(root):
  """Exercise the packaged server on loopback only. Never start a watchdog or use device Params."""
  if any(Path(path).exists() for path in ("/TICI", "/AGNOS", "/data/openpilot")):
    raise ValueError("isolated ARM64 host required for web test")
  with tempfile.TemporaryDirectory() as tmp:
    data = Path(tmp)
    directory = root / "rust/bin"
    env = {"HOME": tmp, "PATH": "/usr/bin:/bin", "LD_LIBRARY_PATH": str(directory / "lib"),
           "OPENPILOT_ROOT": str(root), "BASEDIR": str(root), "OPENPILOT_PREFIX": data.name, "SIMULATION": "1",
           "PARAMS_ROOT": str(data / "params"), "CARROT_DATA_DIR": str(data / "carrot"),
           "JETLINK_MODEL_CACHE": str(data / "jetlink"), "CARROT_BIG_MODEL_DIR": str(data / "models")}
    with socket.socket() as listener:
      listener.bind(("127.0.0.1", 0))
      port = listener.getsockname()[1]
    args = [directory / "openpilot-ssikssik-server", "--host", "127.0.0.1", "--port", str(port)]
    with subprocess.Popen(args, cwd=root, env=env) as proc:
      try:
        for _ in range(100):
          if proc.poll() is not None:
            raise RuntimeError(f"web server exited during startup: {proc.returncode}")
          try:
            with socket.create_connection(("127.0.0.1", port), timeout=1):
              break
          except ConnectionRefusedError:
            time.sleep(0.05)
        else:
          raise TimeoutError("packaged web server did not start")
        for path in ("/", "/js/generated/drive.js", "/api/obd/live", "/api/settings"):
          with closing(http.client.HTTPConnection("127.0.0.1", port, timeout=5)) as connection:
            connection.request("GET", path)
            response = connection.getresponse()
            body = response.read()
          if response.status != 200 or not body:
            raise ValueError(f"web check failed for {path}: {response.status}")
          if path == "/api/obd/live":
            state = json.loads(body)
            if state["onroad"] or state["running"] or not state["meta"]:
              raise ValueError("expected idle OBD service with diagnostic metadata")
          if path == "/api/settings" and json.loads(body)["ok"] is not True:
            raise ValueError("packaged settings unavailable")
        print("Loopback web, drive JS, idle OBD metadata and settings verified")
      finally:
        proc.terminate()
        try:
          proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
          proc.kill()
          raise


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("release", type=Path)
  modes = parser.add_mutually_exclusive_group(required=True)
  modes.add_argument("--model", choices=("cd210", "cheddar", "dtr6", "scarab", "k-model"))
  modes.add_argument("--check", type=Path)
  parser.add_argument("--base")
  parser.add_argument("--check-web", action="store_true", help="also start an isolated loopback server on the build host")
  args = parser.parse_args()
  release = args.release.resolve()
  if args.check:
    verify(args.check.resolve(), release)
    if args.check_web:
      check_web(args.check.resolve())
  else:
    if args.check_web:
      parser.error("--check-web requires --check")
    if not args.base:
      parser.error("--base is required for runtime preparation")
    print(build(release, args.model, args.base))


if __name__ == "__main__":
  main()
