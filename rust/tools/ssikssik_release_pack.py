"""Pack verified schema-3 (CAS delta) and schema-2 incremental ARM64 runtime releases."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tarfile
import tempfile

if __package__:
  from . import ssikssik_manager as manager, ssikssik_runtime as runtime
else:
  import ssikssik_manager as manager
  import ssikssik_runtime as runtime

ROOT = manager.ROOT
PINS = ROOT / "rust/ci/runtime"
LOCAL_MODELS_RELEASE_BASE = (
  "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-local-models-v1"
)
K_MODEL_RELEASE_BASE = "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-k-model-v1"
# The Scarab C4 worker graph, already compiled; its graph hash stays pinned in ssikssik_runtime.
SCARAB_RELEASE_BASE = (
  "https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-scarab-v1"
)
# Must stay aligned with rust/crates/runtime-installer/src/identity.rs:SOURCE_ASSETS.
SOURCE_ASSETS = (
  "openpilot/selfdrive/assets/fonts/KaiGenGothicKR-Bold.ttf",
  "openpilot/selfdrive/assets/fonts/Pretendard-SemiBold.ttf",
  "openpilot/selfdrive/assets/fonts/wanted/WantedSans-SemiBold.ttf",
  "openpilot/selfdrive/assets/icons_mici/ssikssik_cruse_gap_trimmed.png",
  "openpilot/selfdrive/assets/icons_mici/ssikssik_wheel_lane.png",
  "openpilot/selfdrive/assets/icons_mici/ssikssik_wheel_org.png",
  "openpilot/selfdrive/assets/icons_mici/settings/network/wifi_strength_full.png",
  "openpilot/selfdrive/assets/images/speed_bg.png",
  "openpilot/selfdrive/assets/images/traffic_green.png",
  "openpilot/selfdrive/assets/images/traffic_red.png",
  "openpilot/selfdrive/ssikssik/cluster/assets/images/tpms_toy_car.png",
  "openpilot/selfdrive/ssikssik/web/assets/alert_camera.svg",
  "openpilot/selfdrive/ssikssik/web/assets/alert_police.svg",
  "openpilot/selfdrive/ssikssik/xiaoge/assets/lane.onnx",
  "openpilot/selfdrive/ssikssik/xiaoge/assets/v_asm_model.onnx",
  "panda/board/obj/bootstub.panda.bin",
  "panda/board/obj/bootstub.panda_h7.bin",
  "panda/board/obj/panda.bin.signed",
  "panda/board/obj/panda_h7.bin.signed",
  "panda/board/obj/panda_tesla_wake.bin.signed",
  "panda/board/obj/panda_h7_tesla_wake.bin.signed",
)
TRACKED_SOURCE_ASSETS = tuple(p for p in SOURCE_ASSETS if not p.startswith("panda/board/obj/"))
SOURCE_ASSET_SET = frozenset(SOURCE_ASSETS)
# Keep transition ELF copies of the 3 old REQUIRED binary names so existing
# devices running an older openpilot-runtime-install can validate and stage
# this renamed release cleanly before rebooting into openpilot-ssikssik-*.
LEGACY_REQUIRED_BINARY_ALIASES = {
  "openpilot-carrot-recovery": "openpilot-ssikssik-recovery",
  "openpilot-carrot-server": "openpilot-ssikssik-server",
  "openpilot-carrot-web-watchdog": "openpilot-ssikssik-web-watchdog",
}
BINS_POOL_TAG_RE = re.compile(r"^runtime-bins-v([1-9][0-9]*)$")
HEX64_RE = re.compile(r"^[0-9a-f]{64}$")
MAX_POOL_ASSETS = 750


def sha256_file(path: Path) -> str:
  with path.open("rb") as f:
    return hashlib.file_digest(f, "sha256").hexdigest()


def ensure_local_models(cache_dir: Path, base_url: str = LOCAL_MODELS_RELEASE_BASE,
                        k_model_base: str = K_MODEL_RELEASE_BASE) -> Path:
  """Keep the older DTR6/driver archive usable independently of K-model Nav."""
  groups = (
    ("ssikssik-local-models.sha256", base_url, ("driver-models", "driving-models-dtr6")),
    ("ssikssik-k-model.sha256", k_model_base, ("driving-models-k-model",)),
  )
  for pin, base, names in groups:
    catalogs = [(name, runtime.LOCAL_CATALOGS[name][2]) for name in names]
    if all((cache_dir / name / gen / "index.json").is_file() for name, gen in catalogs):
      continue
    archive_path = fetch_pinned(cache_dir, pin, base)
    with tempfile.TemporaryDirectory(dir=cache_dir, prefix=".unpack-models-") as tmp_dir:
      tmp_root = Path(tmp_dir)
      extract_archive(archive_path, tmp_root)
      for name, gen in catalogs:
        src = tmp_root / name / gen
        runtime.checked(src / "index.json", gen)
        dst = cache_dir / name / gen
        dst.parent.mkdir(parents=True, exist_ok=True)
        if not dst.exists():
          shutil.move(str(src), str(dst))
  return cache_dir


def ensure_scarab(cache_dir: Path, base_url: str = SCARAB_RELEASE_BASE) -> Path:
  """Fetch and verify the pinned Scarab worker graph; return its directory."""
  target = cache_dir / "scarab"
  if scarab_complete(target):
    return target
  archive_path = fetch_pinned(cache_dir, "ssikssik-scarab.sha256", base_url)
  with tempfile.TemporaryDirectory(dir=cache_dir, prefix=".unpack-scarab-") as tmp_dir:
    tmp_root = Path(tmp_dir)
    extract_archive(archive_path, tmp_root)
    if not scarab_complete(tmp_root / "scarab"):
      raise ValueError(f"SHA-256 mismatch: Scarab assets in {archive_path.name}")
    if target.is_symlink() or target.is_file():
      target.unlink()
    elif target.exists():
      shutil.rmtree(target)
    (tmp_root / "scarab").rename(target)
  return target


def scarab_complete(source: Path) -> bool:
  """Every file the runtime packages is present and matches the pinned graph."""
  try:
    graph_path = source / "graph.json"
    if graph_path.is_symlink() or runtime.digest(graph_path) != runtime.SCARAB_GRAPH:
      return False
    graph = json.loads(graph_path.read_bytes())
    expected = [("weights.bin", graph["weights_sha256"])]
    expected += [(f"kernel-{i}.bin", k["binary_sha256"]) for i, k in enumerate(graph["kernels"])]
    return all(not (source / n).is_symlink() and runtime.digest(source / n) == sha for n, sha in expected)
  except (OSError, ValueError, KeyError, TypeError):
    return False


def fetch_pinned(cache_dir: Path, pin_name: str, base_url: str) -> Path:
  """Download one pinned archive once; never trust a cached copy without its hash."""
  pin_line = (PINS / pin_name).read_text(encoding="ascii").strip()
  expected_sha, archive_name = pin_line.split()
  archive_path = cache_dir / archive_name
  cache_dir.mkdir(parents=True, exist_ok=True)
  if not archive_path.is_file() or sha256_file(archive_path) != expected_sha:
    with tempfile.NamedTemporaryFile(dir=cache_dir, delete=False) as tmp:
      tmp_path = Path(tmp.name)
    try:
      subprocess.run(
        ["curl", "--proto", "=https", "--proto-redir", "=https", "-fLsS", "--retry", "3",
         f"{base_url}/{archive_name}", "-o", str(tmp_path)],
        check=True,
      )
      runtime.checked(tmp_path, expected_sha)
      tmp_path.replace(archive_path)
    finally:
      tmp_path.unlink(missing_ok=True)
  return archive_path


def extract_archive(archive_path: Path, root: Path) -> None:
  with subprocess.Popen(["zstd", "-dc", str(archive_path)], stdout=subprocess.PIPE) as zstd:
    assert zstd.stdout is not None
    with tarfile.open(fileobj=zstd.stdout, mode="r|", bufsize=1024 * 1024) as tf:
      for member in tf:
        rel = Path(member.name)
        if rel.is_absolute() or ".." in rel.parts or member.issym() or member.islnk():
          raise ValueError(f"unsafe model archive member: {member.name}")
        tf.extract(member, path=root, filter="data")
    # Drain trailing data so zstd can finish and verify its frame checksum.
    while zstd.stdout.read(1024 * 1024):
      pass
    if zstd.wait() != 0:
      raise ValueError(f"failed to decompress {archive_path.name}")


def copy_overlay_sources(stage: Path) -> None:
  """Copy the tracked SOURCE_ASSETS and DBC files required in the overlay."""
  for rel in TRACKED_SOURCE_ASSETS:
    src = ROOT / rel
    dst = stage / rel
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(src, dst)
    dst.chmod(0o644)

  dbc_dir = stage / "rust/bin/radarcan-dbc"
  dbc_dir.mkdir(parents=True, exist_ok=True)
  for entry in runtime.git("ls-files", "-z", "--", "opendbc_repo/opendbc/dbc/*.dbc").split("\0"):
    if not entry:
      continue
    path = Path(entry)
    if path.parent != Path("opendbc_repo/opendbc/dbc"):
      continue
    dst = dbc_dir / path.name
    shutil.copyfile(ROOT / path, dst)
    dst.chmod(0o644)


def is_metadata_path(rel: str) -> bool:
  return rel.startswith("rust/bin/radarcan-dbc/") or rel in SOURCE_ASSET_SET


def pack_panda_update(stage: Path, metadata_paths: list[str], output_dir: Path, commit: str) -> None:
  """Keep the complete schema-3 bundle for older installers and first installs."""
  paths = [path for path in metadata_paths if path.startswith("panda/board/obj/")]
  if not paths or len(paths) == len(metadata_paths):
    return
  output_dir = output_dir / "patch-inputs"
  output_dir.mkdir(exist_ok=True)
  name = "runtime-patch-panda.tar.gz"
  digest, size, unpacked = write_deterministic_tar_gz(stage, paths, output_dir / name)
  bundle = {"release_tag": f"runtime-{commit}", "name": name, "sha256": digest, "bytes": size,
            "unpacked_bytes": unpacked}
  (output_dir / "panda-update.json").write_text(json.dumps(bundle) + "\n", encoding="utf-8")


def write_deterministic_tar_gz(stage: Path, rel_paths: list[str], out_path: Path) -> tuple[str, int, int]:
  """Pack exact relative paths (regular files and symlinks) into deterministic tar.gz.

  Returns (tar_gz_sha256, tar_gz_bytes, unpacked_regular_bytes).
  """
  unpacked_bytes = 0
  with out_path.open("wb") as raw:
    with gzip.GzipFile(filename="", mode="wb", fileobj=raw, compresslevel=6, mtime=0) as gz:
      with tarfile.open(fileobj=gz, mode="w", format=tarfile.GNU_FORMAT) as tf:
        for rel in sorted(rel_paths):
          src = stage / rel
          info = tarfile.TarInfo(name=rel)
          info.uid = 0
          info.gid = 0
          info.uname = ""
          info.gname = ""
          info.mtime = 0
          if src.is_symlink():
            info.type = tarfile.SYMTYPE
            info.mode = 0o777
            info.size = 0
            info.linkname = os.readlink(src)
            tf.addfile(info)
          elif src.is_file():
            st = src.stat()
            info.type = tarfile.REGTYPE
            info.mode = 0o755 if (st.st_mode & 0o111) else 0o644
            info.size = st.st_size
            unpacked_bytes += st.st_size
            with src.open("rb") as f:
              tf.addfile(info, f)
          else:
            raise ValueError(f"unsupported overlay entry: {src}")
  return sha256_file(out_path), out_path.stat().st_size, unpacked_bytes


def split_companions(stage: Path, paths: list[str], output: Path, tag: str) -> str:
  """Keep small files and links together, after their separately packed large targets."""
  parts = output / "companions-upload"
  parts.mkdir(exist_ok=True)
  large = [p for p in sorted(paths) if not (stage / p).is_symlink() and (stage / p).stat().st_size >= 1024 * 1024]
  small = sorted(set(paths) - set(large))
  if small and large and not any(not (stage / p).is_symlink() and (stage / p).stat().st_size for p in small):
    small.append(large.pop())  # A links-only tar would have zero unpacked bytes.
  groups = [[p] for p in large]
  if small:
    groups.append(small)
  if len(groups) > 990:
    raise ValueError("too many companion release assets")
  index = []
  for i, group in enumerate(groups):
    name = f"part-{i:04d}.tar.gz"
    digest, size, unpacked = write_deterministic_tar_gz(stage, group, parts / name)
    index.append({"path": group[0] if i < len(large) else None,
                  "bundle": {"release_tag": tag, "name": name, "sha256": digest,
                             "bytes": size, "unpacked_bytes": unpacked}})
  path = parts / "parts.json"
  path.write_text(json.dumps(index, sort_keys=True), encoding="utf-8")
  return sha256_file(path)


def write_deterministic_gz(src: Path, out_path: Path) -> tuple[str, int]:
  with src.open("rb") as f_in, out_path.open("wb") as raw:
    with gzip.GzipFile(filename="", mode="wb", fileobj=raw, compresslevel=6, mtime=0) as gz:
      shutil.copyfileobj(f_in, gz, length=1024 * 1024)
  return sha256_file(out_path), out_path.stat().st_size


def build_manifest_entries(stage: Path) -> list[dict]:
  stage = stage.resolve()
  entries = []
  for path in sorted(stage.rglob("*")):
    if path.is_symlink():
      resolved = path.resolve()
      if not resolved.is_relative_to(stage) or not resolved.is_file():
        raise ValueError(f"invalid overlay symlink: {path}")
      rel = path.relative_to(stage).as_posix()
      entries.append({
        "path": rel,
        "sha256": runtime.digest(resolved),
        "executable": bool(resolved.stat().st_mode & 0o111),
      })
    elif path.is_file():
      rel = path.relative_to(stage).as_posix()
      if rel == "rust/runtime-manifest.json":
        continue
      exe = False if rel in SOURCE_ASSET_SET else bool(path.stat().st_mode & 0o111)
      entries.append({
        "path": rel,
        "sha256": runtime.digest(path),
        "executable": exe,
      })
  return entries


def fetch_remote_json(url_base: str, tag: str, filename: str) -> dict | None:
  url = f"{url_base.rstrip('/')}/{tag}/{filename}"
  result = subprocess.run(
    ["curl", "--proto", "=https", "--proto-redir", "=https", "-fLsS", "--connect-timeout", "15", "--max-time", "30", url],
    stdout=subprocess.PIPE,
    stderr=subprocess.DEVNULL,
  )
  if result.returncode != 0 or not result.stdout:
    return None
  try:
    data = json.loads(result.stdout.decode("utf-8"))
  except (UnicodeDecodeError, json.JSONDecodeError):
    return None
  return data if isinstance(data, dict) else None


def fetch_remote_companions_meta(url_base: str, companions_tag: str) -> dict | None:
  return fetch_remote_json(url_base, companions_tag, "companions-meta.json")


def fetch_remote_metadata_meta(url_base: str, metadata_tag: str) -> dict | None:
  return fetch_remote_json(url_base, metadata_tag, "metadata-meta.json")


def _pool_version(tag: str) -> int | None:
  m = BINS_POOL_TAG_RE.match(tag)
  return int(m.group(1)) if m else None


def _valid_pool_asset_entry(pool_tag: str, asset_name: str, info: object) -> dict | None:
  if not isinstance(info, dict):
    return None
  name = info.get("name")
  sha256 = info.get("sha256")
  gz_sha256 = info.get("gz_sha256")
  size = info.get("bytes")
  gz_size = info.get("gz_bytes")
  executable = info.get("executable")
  release_tag = info.get("release_tag")
  if (
    not isinstance(name, str)
    or not name
    or not isinstance(sha256, str)
    or not HEX64_RE.match(sha256)
    or not isinstance(gz_sha256, str)
    or not HEX64_RE.match(gz_sha256)
    or type(size) is not int
    or size <= 0
    or type(gz_size) is not int
    or gz_size <= 0
    or type(executable) is not bool
    or release_tag != pool_tag
    or asset_name != f"bin-{name}-{sha256[:16]}.gz"
  ):
    return None
  return {
    "release_tag": pool_tag,
    "name": name,
    "sha256": sha256,
    "gz_sha256": gz_sha256,
    "bytes": size,
    "gz_bytes": gz_size,
    "executable": executable,
  }


def _reuse_bundle_meta(
  candidate_meta: dict | None,
  manifest_key: str,
  expected_fp: str,
  expected_tag: str,
  expected_name: str,
) -> dict | None:
  if not isinstance(candidate_meta, dict):
    return None
  if (
    candidate_meta.get(manifest_key) == expected_fp
    and candidate_meta.get("release_tag") == expected_tag
    and candidate_meta.get("name") == expected_name
    and isinstance(candidate_meta.get("sha256"), str)
    and HEX64_RE.match(candidate_meta["sha256"])
    and type(candidate_meta.get("bytes")) is int
    and candidate_meta["bytes"] > 0
    and type(candidate_meta.get("unpacked_bytes")) is int
    and candidate_meta["unpacked_bytes"] > 0
  ):
    return {
      "release_tag": expected_tag,
      "name": expected_name,
      "sha256": candidate_meta["sha256"],
      "bytes": candidate_meta["bytes"],
      "unpacked_bytes": candidate_meta["unpacked_bytes"],
    }
  return None


def pack_release_from_stage(
  stage: Path,
  commit: str,
  delta_binary_names: set[str],
  output_dir: Path,
  reuse_companions_meta: Path | None = None,
  reuse_companions_url_base: str | None = None,
  *,
  schema: int = 3,
  reuse_metadata_meta: Path | None = None,
  reuse_metadata_url_base: str | None = None,
  reuse_bins_pools: dict[str, dict] | None = None,
  max_pool_assets: int = MAX_POOL_ASSETS,
) -> dict:
  """Pack an already-staged overlay tree into schema-3 (CAS) or schema-2 incremental release artifacts."""
  if schema not in (2, 3):
    raise ValueError(f"unsupported runtime release schema: {schema}")
  output_dir.mkdir(parents=True, exist_ok=True)
  entries = build_manifest_entries(stage)
  manifest_obj = {
    "schema": 1,
    "source_commit": commit,
    "agnos_version": "20.8",
    "files": runtime.boot_check_order(stage, entries),
  }
  manifest_bytes = (json.dumps(manifest_obj, separators=(",", ":")) + "\n").encode("utf-8")
  manifest_path = output_dir / "runtime-manifest.json"
  manifest_path.write_bytes(manifest_bytes)
  manifest_sha256 = hashlib.sha256(manifest_bytes).hexdigest()

  delta_paths = {f"rust/bin/{name}" for name in delta_binary_names}
  companions_paths: list[str] = []
  binaries_paths: list[str] = []
  metadata_paths: list[str] = []
  delta_entries: list[tuple[str, Path, dict]] = []
  companions_fingerprint_rows = []
  metadata_fingerprint_rows = []
  total_unpacked_bytes = 0

  for entry in entries:
    rel = entry["path"]
    full = stage / rel
    is_sym = full.is_symlink()
    if not is_sym:
      total_unpacked_bytes += full.stat().st_size
    if rel in delta_paths:
      if is_sym or not entry["executable"]:
        raise ValueError(f"delta binary must be a regular executable: {rel}")
      delta_entries.append((rel, full, entry))
      binaries_paths.append(rel)
    elif is_metadata_path(rel):
      metadata_paths.append(rel)
      binaries_paths.append(rel)
      metadata_fingerprint_rows.append({
        "path": rel,
        "sha256": entry["sha256"],
        "executable": entry["executable"],
        "symlink": os.readlink(full) if is_sym else None,
      })
    else:
      companions_paths.append(rel)
      companions_fingerprint_rows.append({
        "path": rel,
        "sha256": entry["sha256"],
        "executable": entry["executable"],
        "symlink": os.readlink(full) if is_sym else None,
      })

  found_delta_paths = {rel for rel, _, _ in delta_entries}
  missing_delta = sorted(delta_paths - found_delta_paths)
  if missing_delta:
    raise ValueError(f"missing compiled Rust binaries in stage: {missing_delta}")

  companions_fp = hashlib.sha256(
    json.dumps(["split-v1", companions_fingerprint_rows], separators=(",", ":"), sort_keys=True).encode("utf-8")
  ).hexdigest()
  companions_tag = f"runtime-companions-{companions_fp[:16]}"
  companions_name = f"openpilot-companions-{companions_fp[:16]}-aarch64.tar.gz"

  candidate_comp = None
  if reuse_companions_meta is not None and reuse_companions_meta.is_file():
    candidate_comp = json.loads(reuse_companions_meta.read_text(encoding="utf-8"))
  elif reuse_companions_url_base:
    candidate_comp = fetch_remote_companions_meta(reuse_companions_url_base, companions_tag)

  # Bind the parts index to the existing descriptor without changing schema 2/3.
  if isinstance(candidate_comp, dict) and re.fullmatch(r"openpilot-split-[0-9a-f]{64}\.tar\.gz", str(candidate_comp.get("name"))):
    companions_name = candidate_comp["name"]
  else:
    candidate_comp = None
  reused_companions = _reuse_bundle_meta(
    candidate_comp,
    "companions_manifest_sha256",
    companions_fp,
    companions_tag,
    companions_name,
  )
  if reused_companions is not None:
    companions_bundle = reused_companions
  else:
    index_sha = split_companions(stage, companions_paths, output_dir, companions_tag)
    companions_name = f"openpilot-split-{index_sha}.tar.gz"
    comp_sha, comp_bytes, comp_unpacked = write_deterministic_tar_gz(
      stage, companions_paths, output_dir / companions_name
    )
    companions_bundle = {
      "release_tag": companions_tag,
      "name": companions_name,
      "sha256": comp_sha,
      "bytes": comp_bytes,
      "unpacked_bytes": comp_unpacked,
    }
    (output_dir / "companions-meta.json").write_text(
      json.dumps({
        "companions_manifest_sha256": companions_fp,
        **companions_bundle,
      }, indent=2, sort_keys=True) + "\n",
      encoding="utf-8",
    )

  delta_files: dict[str, dict] = {}
  binaries_bundle = None
  metadata_bundle = None
  metadata_tag = ""
  active_pool_tag = ""

  if schema == 2:
    def _compress_v2(item: tuple[str, Path, dict]) -> tuple[str, dict]:
      rel, full, entry = item
      name = Path(rel).name
      asset_name = f"bin-{name}.gz"
      gz_sha256, gz_bytes = write_deterministic_gz(full, output_dir / asset_name)
      return rel, {
        "asset": asset_name,
        "sha256": entry["sha256"],
        "gz_sha256": gz_sha256,
        "gz_bytes": gz_bytes,
        "bytes": full.stat().st_size,
        "executable": True,
      }

    max_workers = max(1, min(8, os.cpu_count() or 4, len(delta_entries)))
    with ThreadPoolExecutor(max_workers=max_workers) as pool:
      for rel, info in pool.map(_compress_v2, delta_entries):
        delta_files[rel] = info

    binaries_name = f"openpilot-binaries-{commit}-aarch64.tar.gz"
    bins_sha, bins_bytes, bins_unpacked = write_deterministic_tar_gz(
      stage, binaries_paths, output_dir / binaries_name
    )
    binaries_bundle = {
      "release_tag": f"runtime-{commit}",
      "name": binaries_name,
      "sha256": bins_sha,
      "bytes": bins_bytes,
      "unpacked_bytes": bins_unpacked,
    }

    if metadata_paths:
      metadata_name = f"openpilot-metadata-{commit}-aarch64.tar.gz"
      meta_sha, meta_bytes, meta_unpacked = write_deterministic_tar_gz(
        stage, metadata_paths, output_dir / metadata_name
      )
      metadata_bundle = {
        "release_tag": f"runtime-{commit}",
        "name": metadata_name,
        "sha256": meta_sha,
        "bytes": meta_bytes,
        "unpacked_bytes": meta_unpacked,
      }
  else:
    # Schema 3: content-addressed shared binary pool + content-addressed metadata bundle.
    pools_by_version: list[tuple[int, str, dict]] = []
    for pool_tag, pool_data in (reuse_bins_pools or {}).items():
      ver = _pool_version(pool_tag)
      if ver is not None and isinstance(pool_data, dict):
        pools_by_version.append((ver, pool_tag, pool_data))
    pools_by_version.sort(key=lambda item: item[0])

    # Prefer newest pools first when multiple pools contain the same binary so older pools drain naturally.
    reusable_index: dict[tuple[str, str, int, bool], tuple[str, str, dict]] = {}
    pool_valid_assets: dict[str, dict[str, dict]] = {}
    pool_live_counts: dict[str, int] = {}
    for _, pool_tag, pool_data in reversed(pools_by_version):
      live_raw = pool_data.get("live_assets")
      live_set = set(live_raw) if isinstance(live_raw, list) else None
      meta = pool_data.get("meta")
      meta_assets = meta.get("assets") if isinstance(meta, dict) else None
      valid_for_pool: dict[str, dict] = {}
      if isinstance(meta_assets, dict):
        for asset_name, raw_info in meta_assets.items():
          if live_set is not None and asset_name not in live_set:
            continue
          validated = _valid_pool_asset_entry(pool_tag, asset_name, raw_info)
          if validated is None:
            continue
          valid_for_pool[asset_name] = validated
          key = (validated["name"], validated["sha256"], validated["bytes"], validated["executable"])
          reusable_index.setdefault(key, (pool_tag, asset_name, validated))
      pool_valid_assets[pool_tag] = valid_for_pool
      pool_live_counts[pool_tag] = len(live_set) if live_set is not None else len(valid_for_pool)

    to_upload: list[tuple[str, Path, dict, int, str]] = []
    for rel, full, entry in delta_entries:
      name = Path(rel).name
      raw_bytes = full.stat().st_size
      sha = entry["sha256"]
      key = (name, sha, raw_bytes, True)
      cached = reusable_index.get(key)
      if cached is not None:
        pool_tag, asset_name, info = cached
        delta_files[rel] = {
          "release_tag": pool_tag,
          "asset": asset_name,
          "sha256": info["sha256"],
          "gz_sha256": info["gz_sha256"],
          "gz_bytes": info["gz_bytes"],
          "bytes": info["bytes"],
          "executable": True,
        }
      else:
        asset_name = f"bin-{name}-{sha[:16]}.gz"
        to_upload.append((rel, full, entry, raw_bytes, asset_name))

    if pools_by_version:
      latest_ver, latest_tag, latest_data = pools_by_version[-1]
      latest_count = pool_live_counts[latest_tag]
      if to_upload and (latest_count + len(to_upload) + 1 > max_pool_assets):
        active_pool_tag = f"runtime-bins-v{latest_ver + 1}"
        active_pool_assets: dict[str, dict] = {}
      else:
        active_pool_tag = latest_tag
        active_pool_assets = dict(pool_valid_assets.get(latest_tag, {}))
    else:
      active_pool_tag = "runtime-bins-v1"
      active_pool_assets = {}

    if to_upload:
      bins_upload_dir = output_dir / "bins-upload"
      bins_upload_dir.mkdir(parents=True, exist_ok=True)

      def _compress_v3(item: tuple[str, Path, dict, int, str]) -> tuple[str, str, dict, dict]:
        rel, full, entry, raw_bytes, asset_name = item
        name = Path(rel).name
        gz_sha256, gz_bytes = write_deterministic_gz(full, bins_upload_dir / asset_name)
        delta_entry = {
          "release_tag": active_pool_tag,
          "asset": asset_name,
          "sha256": entry["sha256"],
          "gz_sha256": gz_sha256,
          "gz_bytes": gz_bytes,
          "bytes": raw_bytes,
          "executable": True,
        }
        pool_entry = {
          "release_tag": active_pool_tag,
          "name": name,
          "sha256": entry["sha256"],
          "gz_sha256": gz_sha256,
          "gz_bytes": gz_bytes,
          "bytes": raw_bytes,
          "executable": True,
        }
        return rel, asset_name, delta_entry, pool_entry

      max_workers = max(1, min(8, os.cpu_count() or 4, len(to_upload)))
      with ThreadPoolExecutor(max_workers=max_workers) as pool:
        for rel, asset_name, delta_entry, pool_entry in pool.map(_compress_v3, to_upload):
          delta_files[rel] = delta_entry
          active_pool_assets[asset_name] = pool_entry

      (output_dir / "bins-meta.json").write_text(
        json.dumps({
          "schema": 1,
          "pool_tag": active_pool_tag,
          "assets": dict(sorted(active_pool_assets.items())),
        }, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
      )

    if metadata_paths:
      pack_panda_update(stage, metadata_paths, output_dir, commit)
      metadata_fp = hashlib.sha256(
        json.dumps(metadata_fingerprint_rows, separators=(",", ":"), sort_keys=True).encode("utf-8")
      ).hexdigest()
      metadata_tag = f"runtime-metadata-{metadata_fp[:16]}"
      metadata_name = f"openpilot-metadata-{metadata_fp[:16]}-aarch64.tar.gz"
      candidate_meta = None
      if reuse_metadata_meta is not None and reuse_metadata_meta.is_file():
        candidate_meta = json.loads(reuse_metadata_meta.read_text(encoding="utf-8"))
      elif reuse_metadata_url_base:
        candidate_meta = fetch_remote_metadata_meta(reuse_metadata_url_base, metadata_tag)

      reused_meta = _reuse_bundle_meta(
        candidate_meta,
        "metadata_manifest_sha256",
        metadata_fp,
        metadata_tag,
        metadata_name,
      )
      if reused_meta is not None:
        metadata_bundle = reused_meta
      else:
        meta_sha, meta_bytes, meta_unpacked = write_deterministic_tar_gz(
          stage, metadata_paths, output_dir / metadata_name
        )
        metadata_bundle = {
          "release_tag": metadata_tag,
          "name": metadata_name,
          "sha256": meta_sha,
          "bytes": meta_bytes,
          "unpacked_bytes": meta_unpacked,
        }
        (output_dir / "metadata-meta.json").write_text(
          json.dumps({
            "metadata_manifest_sha256": metadata_fp,
            **metadata_bundle,
          }, indent=2, sort_keys=True) + "\n",
          encoding="utf-8",
        )

  bundles: dict[str, dict] = {"companions": companions_bundle}
  if binaries_bundle is not None:
    bundles["binaries"] = binaries_bundle
  if metadata_bundle is not None:
    bundles["metadata"] = metadata_bundle

  descriptor = {
    "schema": schema,
    "source_commit": commit,
    "architecture": "aarch64",
    "agnos_version": "20.8",
    "manifest_sha256": manifest_sha256,
    "manifest_bytes": len(manifest_bytes),
    "unpacked_bytes": total_unpacked_bytes,
    "bundles": bundles,
    "delta_files": dict(sorted(delta_files.items())),
  }
  (output_dir / "runtime-release.json").write_text(
    json.dumps(descriptor, indent=2, sort_keys=True) + "\n",
    encoding="utf-8",
  )
  (output_dir / "companions-tag.txt").write_text(companions_tag + "\n", encoding="utf-8")
  if metadata_tag:
    (output_dir / "metadata-tag.txt").write_text(metadata_tag + "\n", encoding="utf-8")
  if active_pool_tag:
    (output_dir / "bins-pool-tag.txt").write_text(active_pool_tag + "\n", encoding="utf-8")
  return descriptor


def stage_overlay(
  release: Path,
  model: str,
  base: str,
  local_models_base: str,
  scratch: Path,
  scarab_base: str = SCARAB_RELEASE_BASE,
  k_model_base: str = K_MODEL_RELEASE_BASE,
) -> Path:
  store = Path(os.environ["OPENPILOT_BUILD_STORE"])
  local = Path(os.environ.get("SSIKSSIK_RUNTIME_INPUTS", ROOT / "device-inputs"))
  parts = runtime.inputs(base, local, store / "runtime-inputs", PINS / "ssikssik-assets.sha256")
  models_cache = ensure_local_models(store / "ssikssik-models", local_models_base, k_model_base)
  scarab_dir = ensure_scarab(store / "ssikssik-scarab", scarab_base)

  stage = scratch / "overlay"
  stage.mkdir()
  runtime.firmware(stage, scratch)
  for fw in runtime.FIRMWARE:
    (stage / "panda/board/obj" / fw).chmod(0o644)
  for group in parts.values():
    runtime.unpack(group, stage)
  copy_overlay_sources(stage)
  bin_dir = stage / "rust/bin"
  runtime.package_x264(bin_dir)
  runtime.local_models(bin_dir, release, local, models_cache)
  runtime.scarab(bin_dir, scarab_dir)
  runtime.egpu_models(bin_dir)
  for name in sorted(manager.binary_names()):
    dst = bin_dir / name
    shutil.copyfile(release / name, dst)
    dst.chmod(0o755)
  for legacy_name, target_name in sorted(LEGACY_REQUIRED_BINARY_ALIASES.items()):
    dst = bin_dir / legacy_name
    shutil.copyfile(release / target_name, dst)
    dst.chmod(0o755)
  model_cfg = bin_dir / "ssikssik-internal-model.json"
  model_cfg.write_text(json.dumps({"selected": model}) + "\n", encoding="utf-8")
  model_cfg.chmod(0o644)
  return stage


def verify_staged_release(stage: Path, output_dir: Path, release: Path, commit: str) -> None:
  """Verify ARM64 dependencies, zero Python leakage, and installer+launcher checks on a fresh checkout."""
  bin_dir = stage / "rust/bin"
  manifest_data = json.loads((output_dir / "runtime-manifest.json").read_text(encoding="utf-8"))
  runtime.check_native_files(stage, manifest_data["files"])
  libraries = runtime._optional_libraries(bin_dir)

  env = dict(os.environ, LD_LIBRARY_PATH=str(bin_dir / "lib"))
  loader = "/lib/ld-linux-aarch64.so.1"
  for name in sorted(manager.binary_names() | {"ffmpeg", "ffprobe", "openssl"}):
    deps = subprocess.check_output([loader, "--list", bin_dir / name], env=env, text=True)
    runtime._check_dependencies(bin_dir, name, deps)
  for path in libraries:
    deps = subprocess.check_output([loader, "--library-path", path.parent, "--list", path], env=env, text=True)
    runtime._check_dependencies(bin_dir, path.name, deps)

  # Verify packed release against a fresh clone of HEAD using openpilot-runtime-install --check
  # and openpilot-launch --verify-package / --check-services.
  with tempfile.TemporaryDirectory(prefix="verify-release-") as tmp:
    checkout = Path(tmp) / "openpilot"
    subprocess.run(
      ["git", "clone", "--no-hardlinks", "--dissociate", "--", str(ROOT), str(checkout)],
      check=True,
      stdout=subprocess.DEVNULL,
      stderr=subprocess.DEVNULL,
    )
    subprocess.run(["git", "checkout", "--detach", commit], cwd=checkout, check=True, stdout=subprocess.DEVNULL)
    shutil.copytree(stage / "rust/bin", checkout / "rust/bin", symlinks=True)
    shutil.copyfile(output_dir / "runtime-manifest.json", checkout / "rust/runtime-manifest.json")
    for rel in SOURCE_ASSETS:
      dst = checkout / rel
      dst.parent.mkdir(parents=True, exist_ok=True)
      shutil.copyfile(stage / rel, dst)
      dst.chmod(0o644)
    clean_env = dict(os.environ, LD_LIBRARY_PATH="")
    subprocess.run([release / "openpilot-runtime-install", "--root", checkout, "--check"], env=clean_env, check=True)
    subprocess.run([release / "openpilot-launch", "--verify-package", "--root", checkout], env=clean_env, check=True)
    subprocess.run([release / "openpilot-launch", "--check-services", "--root", checkout], env=clean_env, check=True)
    descriptor = json.loads((output_dir / "runtime-release.json").read_text(encoding="utf-8"))
    manifest_raw = (output_dir / "runtime-manifest.json").read_bytes()
    if descriptor["manifest_bytes"] != len(manifest_raw) or descriptor["manifest_sha256"] != hashlib.sha256(manifest_raw).hexdigest():
      raise ValueError("runtime-release.json manifest hash mismatch")
    manifest_map = {item["path"]: item for item in manifest_data["files"]}
    for rel, info in descriptor["delta_files"].items():
      m = manifest_map.get(rel)
      if not m or m["sha256"] != info["sha256"] or m["executable"] != info["executable"]:
        raise ValueError(f"runtime-release.json delta entry disagrees with manifest: {rel}")
    print(f"Verified packed schema-{descriptor['schema']} release for {commit}: {len(manifest_data['files'])} files, 65 services OK")


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("release", type=Path, help="Cargo target release directory containing ARM64 binaries")
  parser.add_argument("--output", type=Path, required=True, help="Directory to write release assets")
  parser.add_argument("--model", choices=("cd210", "cheddar", "dtr6", "scarab", "k-model"), default="scarab")
  parser.add_argument("--schema", type=int, choices=(2, 3), default=3)
  parser.add_argument("--base", required=True, help="Base URL for pinned upstream assets/cheddar")
  parser.add_argument("--local-models-base", default=LOCAL_MODELS_RELEASE_BASE)
  parser.add_argument("--scarab-base", default=SCARAB_RELEASE_BASE)
  parser.add_argument("--k-model-base", default=K_MODEL_RELEASE_BASE)
  parser.add_argument("--reuse-companions-meta", type=Path, default=None)
  parser.add_argument("--reuse-companions-url-base", default=None,
                      help="Release download base URL to check for existing companions-meta.json")
  parser.add_argument("--reuse-metadata-meta", type=Path, default=None)
  parser.add_argument("--reuse-metadata-url-base", default=None,
                      help="Release download base URL to check for existing metadata-meta.json")
  parser.add_argument("--reuse-bins-pools-json", type=Path, default=None,
                      help="JSON file describing existing runtime-bins-v* pools (meta + live_assets)")
  parser.add_argument("--verify", action="store_true", help="Run ARM64 ldd, installer, and launcher verification")
  args = parser.parse_args()

  commit = runtime.git("rev-parse", "--verify", "HEAD")
  release = args.release.resolve()
  output_dir = args.output.resolve()
  reuse_bins_pools = None
  if args.reuse_bins_pools_json is not None and args.reuse_bins_pools_json.is_file():
    reuse_bins_pools = json.loads(args.reuse_bins_pools_json.read_text(encoding="utf-8"))
  metadata_url_base = args.reuse_metadata_url_base or args.reuse_companions_url_base
  with tempfile.TemporaryDirectory(prefix="ssikssik-release-pack-") as tmp:
    scratch = Path(tmp)
    stage = stage_overlay(release, args.model, args.base, args.local_models_base, scratch, args.scarab_base, args.k_model_base)
    descriptor = pack_release_from_stage(
      stage,
      commit,
      manager.binary_names() | set(LEGACY_REQUIRED_BINARY_ALIASES),
      output_dir,
      schema=args.schema,
      reuse_companions_meta=args.reuse_companions_meta,
      reuse_companions_url_base=args.reuse_companions_url_base,
      reuse_metadata_meta=args.reuse_metadata_meta,
      reuse_metadata_url_base=metadata_url_base,
      reuse_bins_pools=reuse_bins_pools,
    )
    if args.verify:
      verify_staged_release(stage, output_dir, release, commit)
  upload_dir = output_dir / "bins-upload"
  uploaded_bins = sorted(upload_dir.glob("bin-*.gz")) if upload_dir.is_dir() else []
  print(json.dumps({
    "schema": descriptor["schema"],
    "commit": commit,
    "companions_tag": descriptor["bundles"]["companions"]["release_tag"],
    "companions_bytes": descriptor["bundles"]["companions"]["bytes"],
    "binaries_bytes": descriptor["bundles"].get("binaries", {}).get("bytes", 0),
    "metadata_tag": descriptor["bundles"].get("metadata", {}).get("release_tag", ""),
    "metadata_bytes": descriptor["bundles"].get("metadata", {}).get("bytes", 0),
    "delta_count": len(descriptor["delta_files"]),
    "new_delta_uploads": len(uploaded_bins),
    "new_delta_bytes": sum(p.stat().st_size for p in uploaded_bins),
  }, sort_keys=True))


if __name__ == "__main__":
  main()
