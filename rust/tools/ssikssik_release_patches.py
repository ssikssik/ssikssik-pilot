"""Build optional binary patches from recent releases to the release being published.

The device installer downloads these instead of complete executables when its
installed files match. They are never required: a missing or unusable patch
only means the complete file is downloaded.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import gzip
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time

COMMIT_RE = re.compile(r"^[0-9a-f]{40}$")
# Large match tables find moved code; higher levels take ~20x longer for ~20% less.
ZSTD_ARGS = ["-q", "-f", "-T1", "-12", "--long=27", "--zstd=hlog=24,clog=24"]
MIN_TOTAL_BYTES = 1024 * 1024
MAX_PATCH_RATIO = 0.7
PART_BYTES = 6 * 1024 * 1024
# Match the number of previous releases retained by rust-runtime-release.
MAX_BASES = 8


def fetch(url: str, dest: Path) -> None:
  subprocess.run([
    "curl", "--proto", "=https", "--proto-redir", "=https", "-fLsS", "--retry", "4",
    "--connect-timeout", "15", "--max-time", "180", "-o", str(dest), url,
  ], check=True)


def sha256(path: Path) -> str:
  with path.open("rb") as f:
    return hashlib.file_digest(f, "sha256").hexdigest()


def changed_pairs(old: dict, new: dict) -> dict[tuple[str, str], tuple[dict, dict]]:
  """(old sha, new sha) -> descriptors for each executable that differs."""
  pairs = {}
  for path, info in new["delta_files"].items():
    before = old["delta_files"].get(path)
    if before is not None and before["sha256"] != info["sha256"]:
      pairs.setdefault((before["sha256"], info["sha256"]), (before, info))
  return pairs


class PatchBuilder:
  def __init__(self, url_base: str, local_assets: Path, scratch: Path) -> None:
    self.url_base = url_base
    self.local_assets = local_assets
    self.scratch = scratch
    self.patches: dict[tuple[str, str], Path | None] = {}

  def _asset(self, info: dict) -> Path:
    local = self.local_assets / info["asset"]
    if local.is_file():
      return local
    cached = self.scratch / info["asset"]
    if not cached.is_file():
      pending = cached.with_suffix(".pending")
      fetch(f"{self.url_base}/{info['release_tag']}/{info['asset']}", pending)
      pending.replace(cached)
    return cached

  def _unpack(self, info: dict, dest: Path) -> None:
    with gzip.open(self._asset(info), "rb") as src, dest.open("wb") as dst:
      shutil.copyfileobj(src, dst, 1024 * 1024)
    if sha256(dest) != info["sha256"]:
      raise ValueError(f"asset does not match its SHA-256: {info['asset']}")

  def _build(self, old: dict, new: dict) -> Path | None:
    with tempfile.TemporaryDirectory(dir=self.scratch) as tmp:
      a, b, patch, check = (Path(tmp) / n for n in ("old", "new", "patch", "check"))
      self._unpack(old, a)
      self._unpack(new, b)
      subprocess.run(["zstd", *ZSTD_ARGS, f"--patch-from={a}", str(b), "-o", str(patch)], check=True)
      if patch.stat().st_size > new["gz_bytes"] * MAX_PATCH_RATIO:
        return None
      subprocess.run(["zstd", "-q", "-f", "-d", "--long=27", f"--patch-from={a}", str(patch), "-o", str(check)], check=True)
      if sha256(check) != new["sha256"]:
        raise ValueError(f"patch does not reproduce {new['asset']}")
      return patch.rename(self.scratch / f"{old['sha256']}-{new['sha256']}.zst")

  def build(self, pairs: dict[tuple[str, str], tuple[dict, dict]], workers: int) -> dict[tuple[str, str], Path]:
    todo = [key for key in pairs if key not in self.patches]
    # One download/compression per asset or pair; prefetch avoids concurrent writes of one file.
    assets = {info["asset"]: info for key in todo for info in pairs[key]}
    with ThreadPoolExecutor(max_workers=8) as pool:
      list(pool.map(self._asset, assets.values()))
    with ThreadPoolExecutor(max_workers=workers) as pool:
      for key, path in zip(todo, pool.map(lambda k: self._build(*pairs[k]), todo), strict=True):
        self.patches[key] = path
    return {key: path for key in pairs if (path := self.patches[key]) is not None}


def write_parts(patches: dict[tuple[str, str], Path], base_commit: str, out: Path) -> list[dict]:
  """Concatenate patches into a few similar files the device can fetch in parallel."""
  groups: list[list[tuple[tuple[str, str], Path]]] = []
  size = PART_BYTES
  for item in sorted(patches.items()):
    length = item[1].stat().st_size
    if size + length > PART_BYTES:
      groups.append([])
      size = 0
    groups[-1].append(item)
    size += length
  parts = []
  for i, group in enumerate(groups):
    name = f"runtime-patch-{base_commit[:16]}-{i}.bin"
    entries, data = [], bytearray()
    for (old, new), path in group:
      raw = path.read_bytes()
      entries.append({"base_sha256": old, "sha256": new, "offset": len(data), "bytes": len(raw)})
      data += raw
    (out / name).write_bytes(data)
    parts.append({"name": name, "sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data), "patches": entries})
  return parts


def build_index(descriptor: dict, bases: list[dict], builder: PatchBuilder, out: Path,
                *, max_bases: int, budget: float, workers: int = 4) -> dict:
  start = time.monotonic()
  result: list[dict] = []
  seen: set[frozenset] = set()
  published: list[tuple[set[tuple[str, str]], dict]] = []
  for old in bases:
    if len(result) >= max_bases or time.monotonic() - start > budget:
      break
    pairs = changed_pairs(old, descriptor)
    # Consecutive releases often ship identical executables.
    if frozenset(pairs) in seen or sum(new["gz_bytes"] for _, new in pairs.values()) < MIN_TOTAL_BYTES:
      continue
    seen.add(frozenset(pairs))
    try:
      patches = builder.build(pairs, workers)
    except subprocess.CalledProcessError:
      # A pruned asset from an older base must not discard newer patches.
      print(f"Skipping unavailable base {old['source_commit'][:10]}", file=sys.stderr)
      continue
    if not patches:
      continue
    # Keep the newest base compact. Older bases can reference entire existing
    # parts when every byte is needed, without splitting the newest download.
    parts = []
    for keys, part in published:
      if keys.issubset(patches):
        parts.append(part)
        for key in keys:
          del patches[key]
    for part in write_parts(patches, old["source_commit"], out):
      keys = {(p["base_sha256"], p["sha256"]) for p in part["patches"]}
      published.append((keys, part))
      parts.append(part)
    result.append({"base_commit": old["source_commit"], "parts": parts})
    print(f"{old['source_commit'][:10]}: {sum(len(p['patches']) for p in parts)}/{len(pairs)} patches,",
          f"{sum(p['bytes'] for p in parts)} bytes instead of {sum(n['gz_bytes'] for _, n in pairs.values())}",
          f"({time.monotonic() - start:.0f}s)", flush=True)
  return {"schema": 1, "source_commit": descriptor["source_commit"], "bases": result}


def recent_releases(repo: str, url_base: str, commit: str, scratch: Path, limit: int) -> list[dict]:
  """Published schema-3 descriptors of this commit's ancestors, newest first."""
  tags = set(subprocess.check_output(
    ["gh", "api", "--paginate", f"repos/{repo}/releases?per_page=100", "--jq", ".[].tag_name"], text=True).split())
  history = subprocess.check_output(["git", "log", "--first-parent", "-n", "100", "--format=%H", f"{commit}^"], text=True).split()
  commits = [s for s in history if COMMIT_RE.match(s) and f"runtime-{s}" in tags]

  def read_descriptor(sha: str) -> dict | None:
    path = scratch / f"release-{sha}.json"
    try:
      fetch(f"{url_base}/runtime-{sha}/runtime-release.json", path)
      descriptor = json.loads(path.read_text(encoding="utf-8"))
    except (subprocess.CalledProcessError, ValueError):
      print(f"No descriptor for {sha[:10]}; skipped", file=sys.stderr)
      return None
    if (isinstance(descriptor, dict) and descriptor.get("schema") == 3
        and descriptor.get("source_commit") == sha and isinstance(descriptor.get("delta_files"), dict)):
      return descriptor
    return None

  # Keep Git history order even if the older descriptors arrive first.
  found = []
  with ThreadPoolExecutor(max_workers=4) as pool:
    while commits and len(found) < limit:
      count = limit - len(found)
      batch, commits = commits[:count], commits[count:]
      found.extend(d for d in pool.map(read_descriptor, batch) if d is not None)
  return found


def publish_index(release_out: Path, out: Path, index: dict) -> None:
  # An optional field in the patch index preserves the strict schema-3
  # descriptor and lets older installers keep using the full metadata archive.
  panda_info = release_out / "patch-inputs" / "panda-update.json"
  if panda_info.is_file():
    bundle = json.loads(panda_info.read_text(encoding="utf-8"))
    archive = panda_info.parent / "runtime-patch-panda.tar.gz"
    if (bundle["name"] != archive.name or bundle["release_tag"] != f"runtime-{index['source_commit']}"
        or archive.stat().st_size != bundle["bytes"] or sha256(archive) != bundle["sha256"]):
      raise ValueError("Panda update does not match the release")
    shutil.copyfile(archive, out / archive.name)
    index["panda"] = bundle
  raw_index = (json.dumps(index, separators=(",", ":")) + "\n").encode("utf-8")
  # One bounded request instead of two. Keep the exact manifest bytes first
  # so the installer can verify them against the strict release descriptor.
  manifest = (release_out / "runtime-manifest.json").read_bytes()
  compact = gzip.compress(manifest + raw_index, compresslevel=6, mtime=0)
  publish_compact = len(compact) < len(manifest) and len(compact) <= 1024 * 1024
  if publish_compact:
    (out / "runtime-patch-info.gz").write_bytes(compact)
  if index["bases"] or "panda" in index or publish_compact:
    # Written last: its presence means every part above is complete.
    (out / "runtime-patches.json").write_bytes(raw_index)


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--repo", required=True)
  parser.add_argument("--release-out", type=Path, required=True, help="Directory written by ssikssik_release_pack.py")
  parser.add_argument("--max-bases", type=int, default=MAX_BASES)
  parser.add_argument("--budget", type=float, default=150, help="Seconds after which no further base is started")
  args = parser.parse_args()

  descriptor = json.loads((args.release_out / "runtime-release.json").read_text(encoding="utf-8"))
  url_base = f"https://github.com/{args.repo}/releases/download"
  out = args.release_out / "patches-upload"
  shutil.rmtree(out, ignore_errors=True)
  out.mkdir()
  with tempfile.TemporaryDirectory(prefix="ssikssik-patches-") as tmp:
    scratch = Path(tmp)
    bases = recent_releases(args.repo, url_base, descriptor["source_commit"], scratch, max(MAX_BASES, args.max_bases))
    builder = PatchBuilder(url_base, args.release_out / "bins-upload", scratch)
    index = build_index(descriptor, bases, builder, out, max_bases=args.max_bases, budget=args.budget)
  publish_index(args.release_out, out, index)


if __name__ == "__main__":
  main()
