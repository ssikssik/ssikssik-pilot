"""Prepare installed C4 Rust services offroad. Publish only at the next manager startup."""
from collections import defaultdict
import ctypes
import fcntl
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import sys
import tarfile
import tomllib

from openpilot.common.repo_update import LOCK_PATH, RepoBusyError, repo_lock
from openpilot.system.manager import rust_runtime as rt
from openpilot.system.manager.rust_update import EXIT_DETERMINISTIC, EXIT_LOCK_BUSY, EXIT_TRANSIENT, FAILED_STATE

MANIFEST = "ssikssik-services.sha256"
BIN = Path("rust/bin")
CACHE = Path("rust/.pull")
PREBUILT_FOLDERS = frozenset({"estimators", "support", "guidance", *rt.PERIPHERALS, *rt.OFFLINE})
MAX_PREBUILT_ARCHIVE_BYTES = 256 * 1024 * 1024
MAX_PREBUILT_BINARY_BYTES = 64 * 1024 * 1024
SAFE_RELEASE_TOKEN = re.compile(r"^[A-Za-z0-9._-]+$")
HEX_40 = re.compile(r"^[0-9a-f]{40}$")
HEX_64 = re.compile(r"^[0-9a-f]{64}$")
ELF_AARCH64_MAGIC = b"\x7fELF\x02\x01"
ELF_AARCH64_MACHINE = b"\xb7\x00"
# Existing, pre-updater 8-service receipt. Other groups have pins in rust_runtime.
IMPORTED_ESTIMATORS = "eda546cb3e27575a50b343689aed8f5c716677e4da5c8bba09f3795481a6bcbc"
GLOBAL = ("rust/Cargo.", "rust/rust-toolchain.", "rust/vendor/", "rust/native/", "rust/tools/device_cxx.sh",
          "rust/tools/ssikssik_build.sh", "rust/tools/ssikssik_toolchain.sh", "rust/ci/runtime/ssikssik-gcc.sha256",
          "rust/ci/runtime/build-args.json")
# Non-crate inputs shared by build selection and the clean checkout check.
# A trailing slash marks a directory. Include build.rs and include_str!/include_bytes!
# inputs even for services present only in a standalone package.
VERSION_HEADER = "openpilot/common/version.h"
OFFROAD_ALERTS = "openpilot/selfdrive/selfdrived/alerts_offroad.json"
INPUTS = {"cereal": ("openpilot/cereal/include/", *rt.SCHEMAS), "msgq": ("msgq_repo/", "third_party/linux/"),
          "drive-profiles": ("opendbc_repo/opendbc/car/drive_profiles.json",),
          "loggerd": (VERSION_HEADER,), "camerad-runtime": (VERSION_HEADER,), "pandad": (VERSION_HEADER,),
          "encoderd": (VERSION_HEADER, "third_party/linux/include/", "openpilot/tools/replay/qcom_decoder.h",
                       "openpilot/system/loggerd/encoder/cluster_h264_encoder.cc"),
          "jetlink": ("openpilot/selfdrive/modeld/jetlink/cinque-v3.json",),
          "hardwared": (OFFROAD_ALERTS,), "updated": (OFFROAD_ALERTS,), "selfdrived": (OFFROAD_ALERTS,),
          "lpa": ("openpilot/system/hardware/tici/gsma_ci_bundle.pem",),
          "locationd": ("rednose_repo/",), "paramsd": ("rednose_repo/",),
          "params": ("openpilot/common/params.h", "openpilot/common/params_keys.h")}


class TransientUpdateError(ValueError):
  """Temporary checkout, disk, or external condition; safe to retry later."""


class DeterministicUpdateError(ValueError):
  """Repeatable build, dependency, or release pin failure for the current checkout."""


def require(value, message, *, error=DeterministicUpdateError):
  if not value:
    raise error(message)


def git(*args):
  return subprocess.check_output(["git", "--no-optional-locks", *args], text=True).rstrip("\n")


def clean(head):
  require(git("rev-parse", "HEAD") == head, "checkout moved", error=TransientUpdateError)
  paths = sorted({p.rstrip("/") for inputs in INPUTS.values() for p in inputs})
  require(not git("status", "--porcelain", "--untracked-files=normal", "--", "rust", *paths, "openpilot/common/params*.h",
                  "openpilot/system/manager",
                  "openpilot/selfdrive/ssikssik/lane_type/assets", "openpilot/selfdrive/ssikssik/xiaoge"),
          "dirty build inputs", error=TransientUpdateError)


def digest(path):
  require(not path.is_symlink() and path.is_file(), f"unsafe file {path}")
  with path.open("rb") as f:
    return hashlib.file_digest(f, "sha256").hexdigest()


def write(path, value):
  tmp = path.with_suffix(".tmp")
  tmp.unlink(missing_ok=True)
  with tmp.open("x") as f:
    json.dump(value, f, sort_keys=True)
    f.flush()
    os.fsync(f.fileno())
  tmp.replace(path)


def inputs(groups):
  yield from rt.SCHEMAS
  for key, (_, _, assets) in rt.PERIPHERALS.items():
    if BIN / key in groups:
      yield from assets


def installed(mode):
  # Only update bundles already installed. Never opt a device into more processes.
  base = BIN if mode == "1" else BIN / mode
  groups = {base: dict(rt.SERVICES, **rt.PROFILES[mode])}
  if mode == "estimators" and (base / "openpilot-ubloxd").is_file():
    groups[base]["ubloxd"] = "openpilot-ubloxd"
    for folder, services in [("support", rt.SUPPORT), ("guidance", rt.GUIDANCE),
                             *((k, v[0]) for k, v in rt.PERIPHERALS.items()), *((k, v.services) for k, v in rt.OFFLINE.items())]:
      if (BIN / folder / MANIFEST).is_file():
        groups[BIN / folder] = services
  return groups


def binaries(groups):
  result = {}
  for folder, services in groups.items():
    for name, binary in services.items():
      recipe = "services" if folder == BIN else folder.name
      if name == "ubloxd":
        recipe = "sensors"
      if recipe in rt.OFFLINE:
        recipe = "offline"
      result[folder / binary] = recipe
    if {"sensord", "pigeond"} & services.keys():
      result[folder / rt.CHILD] = folder.name
  return result


def changed_lock_packages(old, new):
  """Track library upgrades through both versions of the Cargo.lock graph."""
  def packages(lock):
    return {(p["name"], p["version"], p.get("source")): p for p in tomllib.loads(lock)["package"]}

  a, b = packages(old), packages(new)
  dirty = {k[0] for k in a.keys() | b.keys() if a.get(k) != b.get(k)}
  dependents = defaultdict(set)
  for package in [*a.values(), *b.values()]:
    for dep in package.get("dependencies", []):
      dependents[dep.split()[0]].add(package["name"])
  return closure(dirty, dependents)


def closure(dirty, dependents):
  pending = list(dirty)
  while pending:
    for dependent in dependents[pending.pop()] - dirty:
      dirty.add(dependent)
      pending.append(dependent)
  return dirty


def affected(changed, targets, lock_packages=()):
  """Find owners and transitive local dependents without downloading an SDK."""
  if any(path.startswith(GLOBAL) for path in changed):
    return set(targets)
  crates = Path("rust/crates")
  owners, deps, dirty = {}, defaultdict(set), set()
  for manifest in crates.glob("*/Cargo.toml"):
    data = tomllib.loads(manifest.read_text())
    folder = manifest.parent.name
    if data["package"]["name"] in lock_packages:
      dirty.add(folder)
    for binary in data.get("bin", []) + [{"name": data["package"]["name"]}]:
      # An explicit binary can share its name with another library package (camerad).
      owners.setdefault(binary["name"], set()).add(folder)
    for section in (data, *data.get("target", {}).values()):
      for key in ("dependencies", "build-dependencies"):
        for spec in section.get(key, {}).values():
          if isinstance(spec, dict) and "path" in spec:
            deps[Path(spec["path"]).name].add(folder)
  # One package contains three distinct programs. Changes below a single
  # program directory need not rebuild the other two.
  private = {"obd": "ssikssik-obdd", "lane": "ssikssik-ccnc-lane-type", "bt2": "ssikssik-bt2"}
  direct = set()
  for path in changed:
    if path.startswith("rust/crates/ssikssik-services/src/") and path.split("/")[4] in private:
      direct.add(private[path.split("/")[4]])
    elif path.startswith("rust/crates/") and not path.endswith(".md"):
      dirty.add(path.split("/")[2])
  for name, inputs in INPUTS.items():
    if any(path.startswith(p) if p.endswith("/") else path == p for p in inputs for path in changed):
      dirty.add(name)
  closure(dirty, deps)
  return {p for p in targets if p.name in direct or not owners[p.name].isdisjoint(dirty)}


def receipts(groups, root=Path(".")):
  checks = {str(folder): digest(root / folder / MANIFEST) for folder in groups}
  decoder = BIN / "estimators/openpilot-ubloxd"
  if BIN / "estimators" in groups and (root / decoder).is_file():
    checks[str(decoder)] = digest(root / decoder)
  return checks


def affected_between(base, head, targets):
  changed = [p for p in git("diff", "--no-renames", "--name-only", "-z", base, head).split("\0") if p]
  lock_packages = set()
  if "rust/Cargo.lock" in changed and subprocess.run(["git", "cat-file", "-e", f"{base}:rust/Cargo.lock"]).returncode == 0:
    lock_packages = changed_lock_packages(git("show", f"{base}:rust/Cargo.lock"), Path("rust/Cargo.lock").read_text())
    changed.remove("rust/Cargo.lock")
  selected = affected(changed, targets, lock_packages)
  for key, (_, _, assets) in rt.PERIPHERALS.items():
    if set(assets).intersection(changed):
      selected.update(p for p in targets if p.parent == BIN / key)
  return selected


def changes(head, groups, before):
  last = CACHE / "last.json"
  base = None
  if last.is_file():
    try:
      state = json.loads(last.read_text())
    except ValueError:
      state = None
    if (isinstance(state, dict) and state.get("receipts") == before and
        isinstance(state.get("head"), str) and re.fullmatch("[0-9a-f]{40}", state["head"])):
      base = state["head"]
  elif (before.get("rust/bin/estimators") == IMPORTED_ESTIMATORS and
        set(rt.runtime_binaries()) == {k for services in groups.values() for k in services}):
    # First upgrade of the verified pre-existing installation. Later pulls can
    # arrive before the first parked window; don't silently skip those commits.
    base = git("log", "-1", "--diff-filter=A", "--format=%H", "--", "rust/tools/ssikssik_update.py")
  targets = binaries(groups)
  if base == head:
    return set()
  if not base or subprocess.run(["git", "merge-base", "--is-ancestor", base, head]).returncode:
    return set(targets)
  return affected_between(base, head, targets)


def checkout_schema():
  lines = [f"{digest(Path(name))}  {name}" for name in rt.SCHEMAS]
  return hashlib.sha256("\n".join(lines).encode("ascii")).hexdigest()


def _validate_prebuilt_entry(entry):
  require(isinstance(entry, tuple) and len(entry) == 4, "invalid PULL_PREBUILT entry")
  source_head, release_tag, asset_name, archive_sha256 = entry
  require(isinstance(source_head, str) and HEX_40.fullmatch(source_head), "invalid prebuilt source_head")
  require(isinstance(release_tag, str) and SAFE_RELEASE_TOKEN.fullmatch(release_tag) and ".." not in release_tag,
          "invalid prebuilt release_tag")
  require(isinstance(asset_name, str) and SAFE_RELEASE_TOKEN.fullmatch(asset_name) and ".." not in asset_name,
          "invalid prebuilt asset_name")
  require(isinstance(archive_sha256, str) and HEX_64.fullmatch(archive_sha256), "invalid prebuilt archive_sha256")
  return source_head, release_tag, asset_name, archive_sha256


def prebuilt_plan(head, selected):
  """Split selected targets into (entry, prebuilt_targets, local_targets)."""
  source_mode = os.getenv("SSIKSSIK_RUST_UPDATE_SOURCE", "auto").strip().lower() or "auto"
  require(source_mode in ("auto", "prebuilt", "local"), f"invalid SSIKSSIK_RUST_UPDATE_SOURCE: {source_mode}")
  if source_mode == "local":
    return None, set(), set(selected)
  schema = checkout_schema()
  raw_entry = getattr(rt, "PULL_PREBUILT", {}).get(schema)
  if raw_entry is None:
    if source_mode == "prebuilt":
      raise DeterministicUpdateError(f"no prebuilt release pinned for schema {schema[:12]}")
    return None, set(), set(selected)
  entry = _validate_prebuilt_entry(raw_entry)
  source_head, release_tag, _, _ = entry
  candidates = {p for p in selected if p.parent.parent == BIN and p.parent.name in PREBUILT_FOLDERS}
  if not candidates:
    if source_mode == "prebuilt":
      raise DeterministicUpdateError("selected targets are outside mixed-31 prebuilt profiles")
    return None, set(), set(selected)
  if head == source_head:
    stale = set()
  elif subprocess.run(["git", "merge-base", "--is-ancestor", source_head, head], stderr=subprocess.DEVNULL).returncode == 0:
    stale = affected_between(source_head, head, candidates)
  else:
    stale = set(candidates)
  prebuilt_targets = candidates - stale
  local_targets = set(selected) - prebuilt_targets
  if source_mode == "prebuilt" and local_targets:
    raise DeterministicUpdateError(
      f"prebuilt release {release_tag} does not cover modified targets: {sorted(str(p) for p in local_targets)}")
  return (entry if prebuilt_targets else None), prebuilt_targets, local_targets


def download_prebuilt(url, dest):
  cmd = [
    "curl", "--proto", "=https", "--proto-redir", "=https", "-fLsS",
    "--connect-timeout", "15", "--max-time", "300",
    "--max-filesize", str(MAX_PREBUILT_ARCHIVE_BYTES),
    "--retry", "2", url, "-o", str(dest),
  ]
  try:
    subprocess.run(cmd, check=True, timeout=330)
  except (subprocess.CalledProcessError, subprocess.TimeoutExpired, OSError) as exc:
    raise TransientUpdateError(f"prebuilt download failed ({url}): {exc}") from exc


def fetch_prebuilt_archive(entry):
  _, release_tag, asset_name, archive_sha256 = _validate_prebuilt_entry(entry)
  override = os.getenv("SSIKSSIK_RUST_PREBUILT_FILE", "").strip()
  if override:
    path = Path(override)
    require(not path.is_symlink() and path.is_file(), f"unsafe prebuilt file override: {path}")
    actual = digest(path)
    require(actual == archive_sha256,
            f"prebuilt file digest mismatch: got {actual[:12]}, expected {archive_sha256[:12]}")
    print(f"Rust prebuilt: using local file {path.name}", flush=True)
    return path

  prebuilt_dir = CACHE / "prebuilt"
  require(not prebuilt_dir.is_symlink(), "unsafe prebuilt cache directory")
  prebuilt_dir.mkdir(exist_ok=True)
  cached = prebuilt_dir / f"{archive_sha256}.tar.zst"
  if cached.is_symlink():
    cached.unlink()
  elif cached.is_file():
    if digest(cached) == archive_sha256:
      print(f"Rust prebuilt: using cached {asset_name}", flush=True)
      return cached
    cached.unlink(missing_ok=True)

  base_url = getattr(rt, "PULL_PREBUILT_BASE_URL", "https://github.com/ssikssik/ssikssik-pilot/releases/download").rstrip("/")
  require(base_url.startswith("https://"), "prebuilt download requires HTTPS")
  url = f"{base_url}/{release_tag}/{asset_name}"
  part = prebuilt_dir / f".{archive_sha256}.part.{os.getpid()}"
  part.unlink(missing_ok=True)
  print(f"Rust prebuilt: downloading {asset_name} ({release_tag})", flush=True)
  try:
    download_prebuilt(url, part)
    actual = digest(part)
    if actual != archive_sha256:
      raise TransientUpdateError(
        f"prebuilt archive digest mismatch for {asset_name}: got {actual[:12]}, expected {archive_sha256[:12]}")
    part.replace(cached)
  except Exception:
    part.unlink(missing_ok=True)
    raise
  return cached


def _extract_prebuilt_stream(stream, wanted, stage):
  extracted = set()
  with tarfile.open(fileobj=stream, mode="r|") as tf:
    for member in tf:
      raw_name = member.name
      if raw_name.startswith("/") or "\\" in raw_name:
        raise DeterministicUpdateError(f"unsafe path in prebuilt archive: {raw_name}")
      parts = PurePosixPath(raw_name).parts
      if not parts:
        continue
      if ".." in parts:
        raise DeterministicUpdateError(f"unsafe traversal path in prebuilt archive: {raw_name}")
      norm = "/".join(parts)
      if member.issym() or member.islnk():
        raise DeterministicUpdateError(f"refusing link in prebuilt archive: {raw_name}")
      if norm not in wanted:
        continue
      require(norm not in extracted, f"duplicate binary in prebuilt archive: {norm}")
      require(member.isreg(), f"non-regular binary in prebuilt archive: {norm}")
      require(0 < member.size <= MAX_PREBUILT_BINARY_BYTES,
              f"unexpected binary size in prebuilt archive ({norm}: {member.size})")
      src = tf.extractfile(member)
      require(src is not None, f"unreadable binary in prebuilt archive: {norm}")
      rel = wanted[norm]
      dest = stage / rel
      tmp = dest.with_name(f".{dest.name}.prebuilt.tmp")
      tmp.unlink(missing_ok=True)
      written = 0
      header = bytearray()
      try:
        with tmp.open("wb") as out_f:
          while True:
            chunk = src.read(256 * 1024)
            if not chunk:
              break
            written += len(chunk)
            if written > MAX_PREBUILT_BINARY_BYTES:
              raise DeterministicUpdateError(f"oversized binary stream in prebuilt archive: {norm}")
            if len(header) < 20:
              header.extend(chunk[:20 - len(header)])
            out_f.write(chunk)
        require(written == member.size, f"truncated binary in prebuilt archive: {norm}")
        require(len(header) >= 20 and bytes(header[:6]) == ELF_AARCH64_MAGIC and
                bytes(header[18:20]) == ELF_AARCH64_MACHINE,
                f"invalid ELF64 AArch64 header in prebuilt archive: {norm}")
        os.chmod(tmp, 0o755)
        tmp.replace(dest)
      except Exception:
        tmp.unlink(missing_ok=True)
        raise
      extracted.add(norm)
  missing = set(wanted) - extracted
  require(not missing, f"prebuilt archive missing binaries: {sorted(missing)}")


def extract_prebuilt(archive, targets, stage):
  wanted = {str(p): p for p in targets}
  try:
    import zstandard
  except ImportError:
    zstandard = None

  try:
    if zstandard is not None:
      dctx = zstandard.ZstdDecompressor()
      with archive.open("rb") as raw_f, dctx.stream_reader(raw_f) as reader:
        _extract_prebuilt_stream(reader, wanted, stage)
    else:
      proc = subprocess.Popen(["zstd", "-dc", str(archive)], stdout=subprocess.PIPE)
      assert proc.stdout is not None
      try:
        _extract_prebuilt_stream(proc.stdout, wanted, stage)
      finally:
        proc.stdout.close()
        if proc.wait() != 0:
          raise DeterministicUpdateError(f"zstd decompression failed for {archive.name}")
  except DeterministicUpdateError:
    raise
  except Exception as exc:
    raise DeterministicUpdateError(f"corrupt prebuilt archive {archive.name}: {exc}") from exc
  print(f"Rust prebuilt: extracted {len(wanted)} verified binaries", flush=True)


def build(targets, stage):
  recipes = defaultdict(list)
  for path, recipe in targets.items():
    recipes[recipe].append(path)
  for recipe, paths in sorted(recipes.items()):
    output = stage / recipe
    output.mkdir()
    names = sorted({p.name for p in paths})
    print(f"Rust {recipe}: {' '.join(names)}", flush=True)
    env = dict(os.environ, SSIKSSIK_BUILD_PYTHON=sys.executable,
               SSIKSSIK_UPDATE_BINS=" ".join(names), SSIKSSIK_UPDATE_OUT=str(output.absolute()),
               CARGO_BUILD_JOBS="2", OPENPILOT_BUILD_STORE=str((CACHE / "store").absolute()),
               CARGO_TARGET_DIR=str((CACHE / "target").absolute()))
    subprocess.run(["bash", "rust/tools/ssikssik_build.sh", recipe], env=env, check=True)
    for path in paths:
      (output / path.name).replace(stage / path)
    output.rmdir()


def refresh(stage, groups, selected):
  # Only rewrite digests for outputs built in this transaction and verified
  # checkout inputs staged alongside them. Never bless a corrupted unchanged
  # binary, changed native library or an unknown file.
  checkout_inputs = set(inputs(groups))
  for folder in groups:
    path = stage / folder / MANIFEST
    lines = []
    for line in path.read_text("ascii").splitlines():
      old, name = line.split("  ", 1)
      if Path(name) in selected:
        old = digest(stage / name)
      elif name in checkout_inputs:
        old = digest(Path(name))
      lines.append(f"{old}  {name}\n")
    path.unlink()  # staging initially shares inodes with the running version
    path.write_text("".join(lines), encoding="ascii")


def _pin_mismatches(stage, groups):
  """Report which pinned bundles in stage differ from rust_runtime release pins."""
  mismatches = []
  try:
    schema_lines = [f"{digest(stage / name)}  {name}" for name in rt.SCHEMAS]
    schema = hashlib.sha256("\n".join(schema_lines).encode("ascii")).hexdigest()
  except (OSError, ValueError):
    return mismatches
  if schema not in rt.UBLOX_SCHEMA_HASHES:
    return mismatches
  decoder_pin, support_pin, guidance_pin = rt.PULL_RELEASES.get(
    schema, (rt.UBLOX_DECODER_SHA256, rt.SUPPORT_MANIFEST_SHA256, rt.GUIDANCE_MANIFEST_SHA256))
  addon_pins = rt.PULL_ADDONS.get(schema, {})
  checks = []
  if BIN / "estimators" in groups and (stage / BIN / "estimators/openpilot-ubloxd").is_file():
    checks.append(("ubloxd", stage / BIN / "estimators/openpilot-ubloxd", decoder_pin))
  for folder, default_pin in (("support", support_pin), ("guidance", guidance_pin)):
    if BIN / folder in groups:
      checks.append((folder, stage / BIN / folder / MANIFEST, default_pin))
  for folder, (_, default_pin, _) in rt.PERIPHERALS.items():
    if BIN / folder in groups:
      checks.append((folder, stage / BIN / folder / MANIFEST, addon_pins.get(folder, default_pin)))
  for folder, addon in rt.OFFLINE.items():
    if BIN / folder in groups:
      checks.append((folder, stage / BIN / folder / MANIFEST, addon_pins.get(folder, addon.pin)))
  for label, path, expected_pin in checks:
    try:
      if digest(path) != expected_pin:
        mismatches.append(label)
    except (OSError, ValueError):
      mismatches.append(label)
  return mismatches


def verify(stage, groups, selected):
  # Reuse the real startup verifier, including all independent manifest pins.
  for name in inputs(groups):
    require(digest(stage / name) == digest(Path(name)), f"input changed: {name}", error=TransientUpdateError)
  expected = {name for services in groups.values() for name in services}
  available = set(rt.runtime_binaries(stage.absolute()))
  if available != expected:
    mismatched = _pin_mismatches(stage, groups)
    extra = (
      f"; mismatched pins: {', '.join(mismatched)} (prebuilt release artifacts required if on-device toolchain/CRT differs)"
      if mismatched else ""
    )
    raise DeterministicUpdateError(f"service, ABI, schema or release pin mismatch: {sorted(expected ^ available)}{extra}")
  for name in sorted(selected):
    lib = stage / name.parent / "lib"
    env = dict(os.environ)
    if lib.is_dir():
      env["LD_LIBRARY_PATH"] = str(lib.absolute())
    result = subprocess.run(["ldd", "-r", str(stage / name)], text=True, capture_output=True, timeout=10, env=env)
    output = result.stdout + result.stderr
    detail = f": {output.strip()}" if output.strip() else ""
    require("not found" not in output and "undefined symbol" not in output and
            (result.returncode == 0 or "statically linked" in output), f"dependencies: {name}{detail}")


def check_pending(pending, groups, head, mode, before):
  ready = json.loads((pending / "ready.json").read_text())
  # An interrupted exchange leaves the new directory live and the old one
  # in pending. Never exchange them a second time on the next boot.
  require(isinstance(ready, dict), "invalid staging record")
  swapped = ready.get("bin_inode") == BIN.stat().st_ino
  if swapped:
    require(ready.get("old_inode") == (pending / BIN).stat().st_ino, "backup directory changed")
    require(ready.get("after") == before, "activated receipts changed")
    before = receipts(groups, pending)
  require(ready.get("head") == head and ready.get("mode") == mode and
          ready.get("before") == before, "installation or checkout changed")
  targets = binaries(groups)
  root = Path(".") if swapped else pending
  require(isinstance(ready.get("files"), dict) and ready["files"], "empty staged artifact list")
  selected = set(targets) if swapped else changes(head, groups, before)
  if not swapped:
    require(set(ready["files"]) == {str(p) for p in selected}, "incomplete staged artifact list")
  for name, expected in ready["files"].items():
    require(Path(name) in targets and digest(root / name) == expected, "staged artifact changed")
  verify(root, groups, selected)
  return swapped


def prepare(head, mode):
  clean(head)
  groups = installed(mode)
  before = receipts(groups)
  pending = CACHE / "pending"
  if pending.is_dir():
    try:
      check_pending(pending, groups, head, mode, before)
      return
    except (ValueError, OSError, subprocess.SubprocessError):
      print("Rust: discarding invalid staging area")
    shutil.rmtree(pending)
  selected = changes(head, groups, before)
  if not selected:
    require(set(rt.runtime_binaries()) == {name for services in groups.values() for name in services}, "invalid existing installation")
    clean(head)
    write(CACHE / "last.json", {"head": head, "receipts": before})
    (CACHE / FAILED_STATE.name).unlink(missing_ok=True)
    print("Rust: no affected installed binaries")
    return
  stage = CACHE / "building"
  if stage.exists():
    shutil.rmtree(stage)
  # SIGKILL on ignition can interrupt the SDK extraction trap. Only this
  # updater uses this cache and the checkout lock excludes another builder.
  for pattern in ("store/.sdk.*", "store/gcc-*/.unpack.*", "store/.x264.*", "prebuilt/.*.part*"):
    for orphan in CACHE.glob(pattern):
      if orphan.is_symlink():
        orphan.unlink(missing_ok=True)
      elif orphan.is_dir():
        shutil.rmtree(orphan)
      elif orphan.is_file():
        orphan.unlink(missing_ok=True)
  prebuilt_entry, prebuilt_targets, local_targets = prebuilt_plan(head, selected)
  min_free = 6 * 1024**3 if local_targets else 1 * 1024**3
  require(shutil.disk_usage(CACHE).free >= min_free,
          f"less than {min_free // 1024**3} GiB free for update cache", error=TransientUpdateError)
  require(not any(p.is_symlink() for p in BIN.rglob("*")), "symlink in installed packages")
  shutil.copytree(BIN, stage / BIN, copy_function=os.link, symlinks=True)
  write(stage / "build.json", {"openpilot": {"git_commit": head}})
  for name in inputs(groups):
    dest = stage / name
    dest.parent.mkdir(exist_ok=True, parents=True)
    shutil.copyfile(name, dest)
  targets = binaries(groups)
  if prebuilt_targets:
    archive = fetch_prebuilt_archive(prebuilt_entry)
    extract_prebuilt(archive, prebuilt_targets, stage)
  if local_targets:
    build({path: targets[path] for path in local_targets}, stage)
  refresh(stage, groups, selected)
  verify(stage, groups, selected)
  clean(head)
  require(before == receipts(groups), "installed bundles changed", error=TransientUpdateError)
  write(stage / "ready.json", {"head": head, "mode": mode, "before": before,
                              "old_inode": BIN.stat().st_ino, "bin_inode": (stage / BIN).stat().st_ino,
                              "after": receipts(groups, stage),
                              "files": {str(p): digest(stage / p) for p in selected}})
  if pending.exists():
    shutil.rmtree(pending)
  stage.rename(pending)
  (CACHE / FAILED_STATE.name).unlink(missing_ok=True)
  print(f"Rust: {len(selected)} binaries verified for next startup")


def exchange(a, b):
  # Linux renameat2(RENAME_EXCHANGE) avoids a window without rust/bin.
  libc = ctypes.CDLL(None, use_errno=True)
  if libc.renameat2(-100, os.fsencode(a), -100, os.fsencode(b), 2):
    raise OSError(ctypes.get_errno(), "atomic Rust directory swap failed")


def activate(mode):
  pending = CACHE / "pending"
  head = git("rev-parse", "HEAD")
  groups = installed(mode)
  clean(head)
  swapped = check_pending(pending, groups, head, mode, receipts(groups))
  clean(head)
  if not swapped:
    exchange(BIN, pending / BIN)
  try:
    require(set(rt.runtime_binaries()) == {name for group in groups.values() for name in group}, "activation failed")
    write(CACHE / "last.json", {"head": head, "receipts": receipts(groups)})
    (CACHE / FAILED_STATE.name).unlink(missing_ok=True)
  except Exception:
    if not swapped:
      exchange(BIN, pending / BIN)
    raise
  previous = CACHE / "previous"
  if previous.exists():
    shutil.rmtree(previous)
  pending.rename(previous)
  prebuilt_dir = CACHE / "prebuilt"
  if prebuilt_dir.is_dir() and not prebuilt_dir.is_symlink():
    shutil.rmtree(prebuilt_dir)
  print(f"Rust: activated {head[:10]}")


def main():
  mode = os.getenv("SSIKSSIK_RUST", "")
  if mode not in rt.PROFILES or not rt.c4_variant() or not Path(".git").exists() or not BIN.is_dir():
    return
  require(all(p.resolve() == p.absolute() for p in (BIN, CACHE, CACHE / "pending")), "unexpected package path")
  CACHE.mkdir(exist_ok=True)
  if sys.argv[1:] == ["activate"]:
    fd = int(os.environ["CARROT_BOOT_LOCK_FD"])
    require(os.path.samestat(os.fstat(fd), os.stat(LOCK_PATH)), "wrong boot lock")
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    activate(mode)
  elif len(sys.argv) == 3 and sys.argv[1] == "prepare":
    os.nice(15)
    with repo_lock():
      prepare(sys.argv[2], mode)
  else:
    raise ValueError("expected prepare HEAD or activate")


def cli() -> int:
  try:
    main()
    return 0
  except RepoBusyError:
    return EXIT_LOCK_BUSY
  except TransientUpdateError as e:
    print(f"Rust update deferred (transient): {e}", file=sys.stderr, flush=True)
    return EXIT_TRANSIENT
  except subprocess.CalledProcessError as e:
    print(f"Rust update deferred: {e}", file=sys.stderr, flush=True)
    if e.returncode == EXIT_LOCK_BUSY:
      return EXIT_LOCK_BUSY
    if e.returncode == EXIT_TRANSIENT:
      return EXIT_TRANSIENT
    return e.returncode if e.returncode and e.returncode > 0 else EXIT_DETERMINISTIC
  except subprocess.TimeoutExpired as e:
    print(f"Rust update deferred (transient): {e}", file=sys.stderr, flush=True)
    return EXIT_TRANSIENT
  except DeterministicUpdateError as e:
    print(f"Rust update deferred (deterministic): {e}", file=sys.stderr, flush=True)
    return EXIT_DETERMINISTIC
  except OSError as e:
    print(f"Rust update deferred (transient): {e}", file=sys.stderr, flush=True)
    return EXIT_TRANSIENT
  except Exception as e:
    print(f"Rust update deferred: {e}", file=sys.stderr, flush=True)
    return EXIT_DETERMINISTIC


if __name__ == "__main__":
  sys.exit(cli())
