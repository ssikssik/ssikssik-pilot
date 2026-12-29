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
import unittest  # noqa: TID251 - release CI runs this suite with the standard library

from rust.tools import ssikssik_release_pack as pack
from rust.tools import ssikssik_release_patches as patches


class ReleasePackTests(unittest.TestCase):
  def test_compact_index_keeps_exact_manifest_and_legacy_metadata_on_reuse(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      stage = self._build_stage(root)
      names = {"openpilot-launch", "jetlinkd-rs"}
      first = root / "first"
      original = pack.pack_release_from_stage(stage, "a" * 40, names, first, schema=3)
      legacy = original["bundles"]["metadata"]
      with tarfile.open(first / legacy["name"]) as archive:
        self.assertIn("panda/board/obj/panda.bin.signed", archive.getnames())
        self.assertIn("rust/bin/radarcan-dbc/hyundai.dbc", archive.getnames())
      out = root / "second"
      commit = "b" * 40
      release = pack.pack_release_from_stage(stage, commit, names, out, schema=3,
                                             reuse_metadata_meta=first / "metadata-meta.json")
      self.assertEqual(legacy, release["bundles"]["metadata"])
      self.assertFalse((out / legacy["name"]).exists())
      upload = out / "patches-upload"
      upload.mkdir()
      patches.publish_index(out, upload, {"source_commit": commit, "schema": 1, "bases": []})
      raw = (upload / "runtime-patches.json").read_bytes()
      compact = (upload / "runtime-patch-info.gz").read_bytes()
      manifest = (out / "runtime-manifest.json").read_bytes()
      self.assertLess(len(compact), len(manifest))
      self.assertEqual(gzip.decompress(compact), manifest + raw)
      panda = json.loads(raw)["panda"]
      self.assertEqual(panda["release_tag"], f"runtime-{commit}")
      file = upload / panda["name"]
      self.assertEqual(file.name, "runtime-patch-panda.tar.gz")
      self.assertEqual(panda["bytes"], file.stat().st_size)
      self.assertEqual(panda["sha256"], pack.sha256_file(file))
      self.assertEqual(file.read_bytes(), (first / "patch-inputs" / file.name).read_bytes())
      with tarfile.open(file) as archive:
        self.assertEqual(archive.getnames(), ["panda/board/obj/panda.bin.signed"])
        self.assertEqual(archive.getmembers()[0].mode, 0o644)
        self.assertEqual(panda["unpacked_bytes"], archive.getmembers()[0].size)

  def test_boot_manifest_prioritizes_large_files_without_changing_entries(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      stage = self._build_stage(root)
      large = ["rust/bin/usbgpu-assets/" + name for name in ("z.bin", "a.bin", "b.bin")]
      for name, mib in zip(large, (17, 16, 16), strict=True):
        with (stage / name).open("wb") as stream:
          stream.truncate(mib * 1024 * 1024)
      original = pack.build_manifest_entries(stage)
      expected = large + [item["path"] for item in original if item["path"] not in large]
      out = root / "out"
      release = pack.pack_release_from_stage(stage, "a" * 40, {"openpilot-launch", "jetlinkd-rs"}, out)
      manifest = out / "runtime-manifest.json"
      self.assertEqual(release["manifest_sha256"], pack.sha256_file(manifest))
      files = json.loads(manifest.read_bytes())["files"]
      self.assertEqual([item["path"] for item in files], expected)
      self.assertCountEqual(files, original)
      pack.runtime.manifest(stage.resolve(), "a" * 40)
      standalone = json.loads((stage / "rust/runtime-manifest.json").read_bytes())
      self.assertEqual([item["path"] for item in standalone["files"]], expected)

  def test_large_companion_split_index_and_legacy_archive(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      stage = self._build_stage(root)
      rel = "rust/bin/usbgpu-assets/model.bin"
      (stage / rel).write_bytes(b"x" * 1048576)
      out = root / "out"
      release = pack.pack_release_from_stage(stage, "a" * 40, {"openpilot-launch", "jetlinkd-rs"}, out, schema=3)
      full = release["bundles"]["companions"]
      parts = out / "companions-upload"
      index = parts / "parts.json"
      self.assertEqual(full["name"], f"openpilot-split-{pack.sha256_file(index)}.tar.gz")
      with tarfile.open(out / full["name"]) as archive:
        expected = archive.getnames()
      actual = []
      rows = json.loads(index.read_bytes())
      self.assertEqual([r["path"] for r in rows], [rel, None])
      for row in rows:
        bundle = row["bundle"]
        file = parts / bundle["name"]
        self.assertEqual(pack.sha256_file(file), bundle["sha256"])
        with tarfile.open(file) as archive:
          actual.extend(archive.getnames())
      self.assertCountEqual(actual, expected)

  def _build_stage(
    self,
    root: Path,
    *,
    name: str = "stage",
    bin_payloads: dict[str, bytes] | None = None,
    dbc_bytes: bytes = b"BO_ 100 MSG: 8 XXX\n",
  ) -> Path:
    base_elf = b"\x7fELF\x02\x01\x01" + b"\x00" * 64
    stage = root / name
    (stage / "rust/bin/lib").mkdir(parents=True)
    (stage / "rust/bin/usbgpu-assets").mkdir(parents=True)
    (stage / "rust/bin/radarcan-dbc").mkdir(parents=True)
    (stage / "panda/board/obj").mkdir(parents=True)

    # Companion regular file + symlink
    lib_real = stage / "rust/bin/lib/libfoo.so.1.0"
    lib_real.write_bytes(base_elf + b"lib")
    lib_real.chmod(0o644)
    os.symlink("libfoo.so.1.0", stage / "rust/bin/lib/libfoo.so.1")
    gpu = stage / "rust/bin/usbgpu-assets/model.bin"
    gpu.write_bytes(b"gpu-data")
    gpu.chmod(0o644)

    # Rust delta binaries
    payloads = bin_payloads or {
      "openpilot-launch": base_elf + b"openpilot-launch",
      "jetlinkd-rs": base_elf + b"jetlinkd-rs",
    }
    for bin_name, payload in payloads.items():
      p = stage / "rust/bin" / bin_name
      p.write_bytes(payload)
      p.chmod(0o755)

    # Metadata files: DBC + Panda firmware source asset
    dbc = stage / "rust/bin/radarcan-dbc/hyundai.dbc"
    dbc.write_bytes(dbc_bytes)
    dbc.chmod(0o644)
    fw = stage / "panda/board/obj/panda.bin.signed"
    fw.write_bytes(b"signed-fw")
    fw.chmod(0o644)
    return stage

  def test_schema3_cas_pool_reuse_metadata_reuse_and_rotation(self):
    commit1 = "a" * 40
    commit2 = "b" * 40
    commit3 = "c" * 40
    base_elf = b"\x7fELF\x02\x01\x01" + b"\x00" * 64
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      stage1 = self._build_stage(root, name="stage1")
      out1 = root / "out1"
      out1_dup = root / "out1_dup"
      d1 = pack.pack_release_from_stage(stage1, commit1, {"openpilot-launch", "jetlinkd-rs"}, out1, schema=3)
      d1_dup = pack.pack_release_from_stage(stage1, commit1, {"openpilot-launch", "jetlinkd-rs"}, out1_dup, schema=3)
      self.assertEqual(d1, d1_dup)
      self.assertEqual(d1["schema"], 3)
      self.assertNotIn("binaries", d1["bundles"])
      self.assertEqual(list(out1.glob("openpilot-binaries-*.tar.gz")), [])
      self.assertTrue(d1["bundles"]["metadata"]["release_tag"].startswith("runtime-metadata-"))
      self.assertEqual((out1 / "bins-pool-tag.txt").read_text(encoding="utf-8").strip(), "runtime-bins-v1")

      # Verify CAS bin-<name>-<sha16>.gz outputs in bins-upload/
      for rel, info in d1["delta_files"].items():
        self.assertEqual(info["release_tag"], "runtime-bins-v1")
        self.assertEqual(info["asset"], f"bin-{Path(rel).name}-{info['sha256'][:16]}.gz")
        gz_path = out1 / "bins-upload" / info["asset"]
        self.assertTrue(gz_path.is_file())
        self.assertEqual(gz_path.stat().st_size, info["gz_bytes"])
        self.assertEqual(pack.sha256_file(gz_path), info["gz_sha256"])
        raw = gzip.decompress(gz_path.read_bytes())
        self.assertEqual(len(raw), info["bytes"])
        self.assertEqual(hashlib.sha256(raw).hexdigest(), info["sha256"])

      pools_v1 = {
        "runtime-bins-v1": {
          "meta": json.loads((out1 / "bins-meta.json").read_text(encoding="utf-8")),
          "live_assets": sorted(p.name for p in (out1 / "bins-upload").glob("bin-*.gz")),
        }
      }

      # Commit 2 with 0 changes reuses companions, metadata, and ALL binaries (0 uploads!).
      out2_same = root / "out2_same"
      d2_same = pack.pack_release_from_stage(
        stage1,
        commit2,
        {"openpilot-launch", "jetlinkd-rs"},
        out2_same,
        schema=3,
        reuse_companions_meta=out1 / "companions-meta.json",
        reuse_metadata_meta=out1 / "metadata-meta.json",
        reuse_bins_pools=pools_v1,
      )
      self.assertEqual(d2_same["bundles"], d1["bundles"])
      self.assertEqual(d2_same["delta_files"], d1["delta_files"])
      self.assertFalse((out2_same / "bins-upload").exists())
      self.assertFalse((out2_same / "bins-meta.json").exists())
      self.assertEqual(list(out2_same.glob("*.tar.gz")), [])

      # Commit 2 changing ONLY jetlinkd-rs uploads ONLY that 1 binary to runtime-bins-v1.
      stage2 = self._build_stage(
        root,
        name="stage2",
        bin_payloads={
          "openpilot-launch": base_elf + b"openpilot-launch",
          "jetlinkd-rs": base_elf + b"jetlinkd-rs-v2",
        },
      )
      out2 = root / "out2"
      d2 = pack.pack_release_from_stage(
        stage2,
        commit2,
        {"openpilot-launch", "jetlinkd-rs"},
        out2,
        schema=3,
        reuse_companions_meta=out1 / "companions-meta.json",
        reuse_metadata_meta=out1 / "metadata-meta.json",
        reuse_bins_pools=pools_v1,
      )
      uploaded2 = sorted(p.name for p in (out2 / "bins-upload").glob("bin-*.gz"))
      self.assertEqual(len(uploaded2), 1)
      self.assertTrue(uploaded2[0].startswith("bin-jetlinkd-rs-"))
      self.assertEqual(d2["delta_files"]["rust/bin/openpilot-launch"], d1["delta_files"]["rust/bin/openpilot-launch"])
      self.assertEqual(d2["delta_files"]["rust/bin/jetlinkd-rs"]["release_tag"], "runtime-bins-v1")
      meta2 = json.loads((out2 / "bins-meta.json").read_text(encoding="utf-8"))
      self.assertEqual(len(meta2["assets"]), 3)  # 2 from v1 + 1 new v2

      # Missing live asset on GitHub (even if in bins-meta.json) forces re-upload so no dangling ref is emitted.
      pools_missing_live = {
        "runtime-bins-v1": {
          "meta": pools_v1["runtime-bins-v1"]["meta"],
          "live_assets": [d1["delta_files"]["rust/bin/jetlinkd-rs"]["asset"]],  # launch missing!
        }
      }
      out_repair = root / "out_repair"
      pack.pack_release_from_stage(
        stage1,
        commit2,
        {"openpilot-launch", "jetlinkd-rs"},
        out_repair,
        schema=3,
        reuse_companions_meta=out1 / "companions-meta.json",
        reuse_metadata_meta=out1 / "metadata-meta.json",
        reuse_bins_pools=pools_missing_live,
      )
      repaired = sorted(p.name for p in (out_repair / "bins-upload").glob("bin-*.gz"))
      self.assertEqual(repaired, [d1["delta_files"]["rust/bin/openpilot-launch"]["asset"]])

      # Pool rotation: when live_count + new + 1 > max_pool_assets, rotates new uploads to runtime-bins-v2
      # while still referencing unchanged binaries from runtime-bins-v1.
      pools_full = {
        "runtime-bins-v1": {
          "meta": meta2,
          "live_assets": list(meta2["assets"].keys()),
        }
      }
      stage3 = self._build_stage(
        root,
        name="stage3",
        bin_payloads={
          "openpilot-launch": base_elf + b"openpilot-launch",
          "jetlinkd-rs": base_elf + b"jetlinkd-rs-v3",
        },
      )
      out3 = root / "out3"
      d3 = pack.pack_release_from_stage(
        stage3,
        commit3,
        {"openpilot-launch", "jetlinkd-rs"},
        out3,
        schema=3,
        reuse_companions_meta=out1 / "companions-meta.json",
        reuse_metadata_meta=out1 / "metadata-meta.json",
        reuse_bins_pools=pools_full,
        max_pool_assets=4,  # 3 live + 1 new + 1 meta = 5 > 4 -> rotate!
      )
      self.assertEqual((out3 / "bins-pool-tag.txt").read_text(encoding="utf-8").strip(), "runtime-bins-v2")
      self.assertEqual(d3["delta_files"]["rust/bin/openpilot-launch"]["release_tag"], "runtime-bins-v1")
      self.assertEqual(d3["delta_files"]["rust/bin/jetlinkd-rs"]["release_tag"], "runtime-bins-v2")
      meta3 = json.loads((out3 / "bins-meta.json").read_text(encoding="utf-8"))
      self.assertEqual(meta3["pool_tag"], "runtime-bins-v2")
      self.assertEqual(list(meta3["assets"].keys()), [d3["delta_files"]["rust/bin/jetlinkd-rs"]["asset"]])

  def test_schema2_legacy_pack_is_deterministic_and_supports_companions_reuse(self):
    commit = "a" * 40
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      stage = self._build_stage(root)
      out1 = root / "out1"
      out2 = root / "out2"
      d1 = pack.pack_release_from_stage(stage, commit, {"openpilot-launch", "jetlinkd-rs"}, out1, schema=2)
      d2 = pack.pack_release_from_stage(stage, commit, {"openpilot-launch", "jetlinkd-rs"}, out2, schema=2)
      self.assertEqual(d1, d2)
      self.assertEqual(d1["schema"], 2)
      self.assertIn("binaries", d1["bundles"])
      self.assertEqual(set(d1["delta_files"].keys()), {"rust/bin/openpilot-launch", "rust/bin/jetlinkd-rs"})
      self.assertIn("metadata", d1["bundles"])

      # Verify delta gz matches exact bytes & SHA-256
      for info in d1["delta_files"].values():
        gz_path = out1 / info["asset"]
        self.assertEqual(gz_path.stat().st_size, info["gz_bytes"])
        self.assertEqual(pack.sha256_file(gz_path), info["gz_sha256"])
        raw = gzip.decompress(gz_path.read_bytes())
        self.assertEqual(len(raw), info["bytes"])
        self.assertEqual(hashlib.sha256(raw).hexdigest(), info["sha256"])

      # Verify companions tarball preserves symlink & exact unpacked bytes
      comp = d1["bundles"]["companions"]
      with tarfile.open(out1 / comp["name"], "r:gz") as tf:
        names = {m.name: m for m in tf.getmembers()}
        self.assertIn("rust/bin/lib/libfoo.so.1", names)
        self.assertTrue(names["rust/bin/lib/libfoo.so.1"].issym())
        self.assertEqual(names["rust/bin/lib/libfoo.so.1"].linkname, "libfoo.so.1.0")
        self.assertNotIn("rust/bin/jetlinkd-rs", names)
        self.assertNotIn("rust/bin/radarcan-dbc/hyundai.dbc", names)

      # Reuse companions-meta.json when companions unchanged -> skips rebuilding companions tar.gz
      out3 = root / "out3"
      d3 = pack.pack_release_from_stage(
        stage,
        commit,
        {"openpilot-launch", "jetlinkd-rs"},
        out3,
        schema=2,
        reuse_companions_meta=out1 / "companions-meta.json",
      )
      self.assertEqual(d3["bundles"]["companions"], d1["bundles"]["companions"])
      self.assertFalse((out3 / comp["name"]).exists())

      # Verify runtime-manifest.json matches descriptor manifest_sha256
      manifest_bytes = (out1 / "runtime-manifest.json").read_bytes()
      self.assertEqual(len(manifest_bytes), d1["manifest_bytes"])
      self.assertEqual(hashlib.sha256(manifest_bytes).hexdigest(), d1["manifest_sha256"])
      manifest = json.loads(manifest_bytes)
      self.assertEqual(manifest["schema"], 1)
      self.assertEqual(manifest["source_commit"], commit)

  def test_source_assets_match_rust_identity_and_local_models_pin(self):
    identity_rs = (pack.ROOT / "rust/crates/runtime-installer/src/identity.rs").read_text(encoding="utf-8")
    fw_match = re.search(r"PANDA_FIRMWARE_ASSETS:\s*\[&str;\s*\d+\]\s*=\s*\[(.*?)\];", identity_rs, re.S)
    self.assertIsNotNone(fw_match)
    fw_assets = tuple(re.findall(r'"([^"]+)"', fw_match.group(1)))
    m = re.search(r"SOURCE_ASSETS:\s*\[&str;\s*\d+\]\s*=\s*\[(.*?)\];", identity_rs, re.S)
    self.assertIsNotNone(m)
    rust_assets = []
    for tok in re.finditer(r'"([^"]+)"|PANDA_FIRMWARE_ASSETS\[(\d+)\]', m.group(1)):
      if tok.group(1) is not None:
        rust_assets.append(tok.group(1))
      else:
        rust_assets.append(fw_assets[int(tok.group(2))])
    self.assertEqual(pack.SOURCE_ASSETS, tuple(rust_assets))
    for rel in pack.TRACKED_SOURCE_ASSETS:
      self.assertTrue((pack.ROOT / rel).is_file(), f"missing tracked source asset: {rel}")

    pin = (pack.PINS / "ssikssik-local-models.sha256").read_text(encoding="ascii").strip()
    sha, name = pin.split()
    self.assertRegex(sha, r"^[0-9a-f]{64}$")
    self.assertTrue(name.endswith(".tar.zst"))

  def test_k_model_does_not_redownload_driver_and_dtr6(self):
    from unittest import mock  # noqa: TID251
    pin = (pack.PINS / "ssikssik-k-model.sha256").read_text(encoding="ascii")
    self.assertRegex(pin, r"^[0-9a-f]{64}  ssikssik-k-model-v[0-9]+\.tar\.zst\n$")
    with tempfile.TemporaryDirectory() as tmp:
      cache = Path(tmp)
      for name, (_, _, generation) in pack.runtime.LOCAL_CATALOGS.items():
        if name != "driving-models-k-model":
          (cache / name / generation).mkdir(parents=True)
          (cache / name / generation / "index.json").touch()
      with mock.patch.object(pack, "fetch_pinned", side_effect=FileNotFoundError) as fetch:
        with self.assertRaises(FileNotFoundError):
          pack.ensure_local_models(cache)
        fetch.assert_called_once_with(cache, "ssikssik-k-model.sha256", pack.K_MODEL_RELEASE_BASE)

  def test_ensure_scarab_verifies_pinned_archive_and_graph(self):
    from unittest import mock  # noqa: TID251
    runtime = pack.runtime
    pin = (pack.PINS / "ssikssik-scarab.sha256").read_text(encoding="ascii")
    self.assertRegex(pin, r"^[0-9a-f]{64}  ssikssik-scarab-v[0-9]+\.tar\.zst\n$")
    with tempfile.TemporaryDirectory() as tmp:
      tmp = Path(tmp)
      src = tmp / "src/scarab"
      src.mkdir(parents=True)
      (src / "weights.bin").write_bytes(b"weights")
      (src / "kernel-0.bin").write_bytes(b"kernel")
      digest = lambda name: hashlib.sha256((src / name).read_bytes()).hexdigest()  # noqa: E731
      (src / "graph.json").write_text(json.dumps({"weights_sha256": digest("weights.bin"),
                                                  "kernels": [{"binary_sha256": digest("kernel-0.bin")}]}))
      members = ["scarab", "scarab/graph.json", "scarab/weights.bin", "scarab/kernel-0.bin"]

      def archive(path, members):
        tar = path.with_suffix("")
        with tarfile.open(tar, "w") as tf:
          for member in members:
            tf.add(tmp / "src" / member, arcname=member, recursive=False)
        subprocess.run(["zstd", "-q", "-f", str(tar), "-o", str(path)], check=True)
        return hashlib.sha256(path.read_bytes()).hexdigest()

      pins = tmp / "pins"
      pins.mkdir()
      cache = tmp / "cache"
      cache.mkdir()
      sha = archive(cache / "scarab.tar.zst", members)
      (pins / "ssikssik-scarab.sha256").write_text(f"{sha}  scarab.tar.zst\n")
      with mock.patch.object(pack, "PINS", pins), mock.patch.object(runtime, "SCARAB_GRAPH", digest("graph.json")), \
           mock.patch.object(pack.subprocess, "run", wraps=subprocess.run) as run:
        target = pack.ensure_scarab(cache, "https://invalid.example")
        self.assertEqual(target, cache / "scarab")
        self.assertEqual(sorted(x.name for x in target.iterdir()), ["graph.json", "kernel-0.bin", "weights.bin"])
        self.assertEqual(pack.ensure_scarab(cache, "https://invalid.example"), target)

        # An incomplete or corrupt cache is rebuilt from the archive, never reused.
        (target / "kernel-0.bin").unlink()
        self.assertTrue((pack.ensure_scarab(cache, "https://invalid.example") / "kernel-0.bin").is_file())
        (target / "graph.json").write_bytes(b"")
        self.assertEqual(digest("graph.json"), hashlib.sha256((pack.ensure_scarab(cache, "x") / "graph.json").read_bytes()).hexdigest())
        shutil.rmtree(target)
        target.write_text("stale file")
        self.assertTrue(pack.ensure_scarab(cache, "x").is_dir())
        self.assertFalse(any("curl" in str(c.args[0]) for c in run.call_args_list))

        shutil.rmtree(target)
        with mock.patch.object(runtime, "SCARAB_GRAPH", "0" * 64):
          with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
            pack.ensure_scarab(cache, "https://invalid.example")
        self.assertFalse(target.exists())

        (tmp / "src/link").symlink_to("scarab/graph.json")
        sha = archive(cache / "scarab.tar.zst", ["scarab", "link"])
        (pins / "ssikssik-scarab.sha256").write_text(f"{sha}  scarab.tar.zst\n")
        with self.assertRaisesRegex(ValueError, "unsafe model archive member"):
          pack.ensure_scarab(cache, "https://invalid.example")

  def test_git_runtime_repair_rechecks_head_before_launch(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      subprocess.run(["git", "init", "-q"], cwd=root, check=True)
      subprocess.run(["git", "-c", "user.email=test@example.invalid", "-c", "user.name=Test",
                      "commit", "-qm", "initial", "--allow-empty"], cwd=root, check=True)
      head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
      shutil.copyfile(pack.ROOT / "launch_openpilot.sh", root / "launch_openpilot.sh")
      (root / "rust/bin").mkdir(parents=True)
      manifest = root / "rust/runtime-manifest.json"
      (root / "matching").write_text(json.dumps({"source_commit": head}))
      installer = b"""#!/bin/bash
[[ $1 == --root && $2 == "$PWD" ]] || exit 1
echo INSTALL
if [[ $REPAIR == ok ]]; then cp matching rust/runtime-manifest.json; fi
exit 0
"""
      blob = gzip.compress(installer)
      (root / "installer.gz").write_bytes(blob)
      (root / "release").write_text(json.dumps({"source_commit": head, "delta_files": {
        "rust/bin/openpilot-runtime-install": {"asset": "installer.gz", "sha256": hashlib.sha256(installer).hexdigest(),
                                              "gz_sha256": hashlib.sha256(blob).hexdigest()}}}))
      for name, body in [
        ("rust/bin/openpilot-launch", '[[ $1 == --root ]] || exit 1\necho LAUNCH'),
        ("curl", """while [[ $# -gt 2 ]]; do url=$1; shift; done
case "$url" in
  */runtime-"$(git rev-parse HEAD)"/runtime-release.json) cp release "$2" ;;
  */installer.gz) cp installer.gz "$2" ;;
  *) exit 1 ;;
esac"""),
      ]:
        (root / name).write_text("#!/bin/bash\n" + body + "\n")
        (root / name).chmod(0o755)
      # Enter the same bootstrap loop on non-AGNOS hosts even with no manifest.
      (root / "rust/.device-build-pending").touch()
      for version, repair, expected in [
        (head, "ok", ["LAUNCH"]), ("a" * 40, "ok", ["INSTALL", "LAUNCH"]),
        ("a" * 40, "stale", ["INSTALL"]), ("", "ok", ["INSTALL", "LAUNCH"]),
        (None, "ok", ["INSTALL", "LAUNCH"]),
      ]:
        with self.subTest(version=version, repair=repair):
          if version is None:
            manifest.unlink()
          else:
            manifest.write_text(json.dumps({"source_commit": version}))
          result = subprocess.run(["bash", "launch_openpilot.sh"], cwd=root, text=True, capture_output=True, timeout=10,
                                  env={"PATH": f"{root}:{os.environ['PATH']}", "REPAIR": repair,
                                       "SSIKSSIK_BOOTSTRAP_MAX_RETRIES": "1", "SSIKSSIK_NO_BOOT_SPINNER": "1",
                                       "SSIKSSIK_OFFLINE_FALLBACK_ROOT": str(root / "absent")})
          self.assertEqual([s for s in result.stdout.splitlines() if s in ("INSTALL", "LAUNCH")], expected, result.stderr)
          self.assertEqual(result.returncode, 1 if repair == "stale" else 0, result.stderr)

  def test_launch_openpilot_prefers_native_rust_runtime(self):
    launcher = pack.ROOT / "launch_openpilot.sh"
    self.assertTrue(os.access(launcher, os.X_OK))
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      (root / "rust/bin").mkdir(parents=True)
      (root / "rust/runtime-manifest.json").write_text("{}\n", encoding="utf-8")
      stub = root / "rust/bin/openpilot-launch"
      stub.write_text("#!/usr/bin/env bash\nprintf 'NATIVE:%s:%s\\n' \"$USBGPU_NATIVE_WORKER\" \"$*\"\n", encoding="utf-8")
      stub.chmod(0o755)
      shutil.copyfile(launcher, root / "launch_openpilot.sh")
      (root / "launch_openpilot.sh").chmod(0o755)
      py_stub = root / "launch_chffrplus.sh"
      py_stub.write_text("#!/usr/bin/env bash\necho PYTHON_FALLBACK >&2\nexit 99\n", encoding="utf-8")
      py_stub.chmod(0o755)

      out = subprocess.check_output(
        ["bash", str(root / "launch_openpilot.sh")],
        cwd=root,
        env={"PATH": os.environ["PATH"]},
        text=True,
      ).strip()
      self.assertEqual(out, f"NATIVE:1:--root {root.resolve()}")

  def test_launch_openpilot_bootstrap_parses_schema2_and_schema3_release_tags(self):
    launcher_text = (pack.ROOT / "launch_openpilot.sh").read_text(encoding="utf-8")
    m = re.search(r"python3 - \"\$rel_json\" \"\$head\" <<'PY'\n(.*?)\nPY", launcher_text, re.S)
    self.assertIsNotNone(m)
    py_snippet = m.group(1)
    head = "a" * 40
    sha64 = "b" * 64
    gz64 = "c" * 64

    with tempfile.TemporaryDirectory() as tmp:
      rel_json = Path(tmp) / "runtime-release.json"

      # Schema 2 (no release_tag -> defaults to runtime-<head>)
      rel_json.write_text(json.dumps({
        "delta_files": {
          "rust/bin/openpilot-runtime-install": {
            "asset": "bin-openpilot-runtime-install.gz",
            "gz_sha256": gz64,
            "sha256": sha64,
          }
        }
      }), encoding="utf-8")
      out2 = subprocess.check_output(["python3", "-c", py_snippet, str(rel_json), head], text=True).strip()
      self.assertEqual(out2, f"runtime-{head} bin-openpilot-runtime-install.gz {gz64} {sha64}")

      # Schema 3 (explicit CAS pool release_tag)
      rel_json.write_text(json.dumps({
        "delta_files": {
          "rust/bin/openpilot-runtime-install": {
            "release_tag": "runtime-bins-v2",
            "asset": "bin-openpilot-runtime-install-0123456789abcdef.gz",
            "gz_sha256": gz64,
            "sha256": sha64,
          }
        }
      }), encoding="utf-8")
      out3 = subprocess.check_output(["python3", "-c", py_snippet, str(rel_json), head], text=True).strip()
      self.assertEqual(out3, f"runtime-bins-v2 bin-openpilot-runtime-install-0123456789abcdef.gz {gz64} {sha64}")

      # Unsafe release_tag rejected
      for bad_tag in ("evil-tag", "runtime-../escape", "runtime-a/b"):
        rel_json.write_text(json.dumps({
          "delta_files": {
            "rust/bin/openpilot-runtime-install": {
              "release_tag": bad_tag,
              "asset": "bin-openpilot-runtime-install-0123456789abcdef.gz",
              "gz_sha256": gz64,
              "sha256": sha64,
            }
          }
        }), encoding="utf-8")
        res = subprocess.run(["python3", "-c", py_snippet, str(rel_json), head], capture_output=True, text=True)
        self.assertNotEqual(res.returncode, 0, f"should reject {bad_tag}")

  def test_launch_openpilot_bootstrap_spinner_starts_and_cleans_up_on_return(self):
    launcher_text = (pack.ROOT / "launch_openpilot.sh").read_text(encoding="utf-8")
    m = re.search(r"(bootstrap_rust_runtime\(\) \{.*?\n\})", launcher_text, re.S)
    self.assertIsNotNone(m)
    fn_src = m.group(1)

    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp) / "repo"
      (root / "rust/bin/lib").mkdir(parents=True)
      subprocess.run(["git", "-C", str(root), "init"], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
      subprocess.run(["git", "-C", str(root), "config", "user.name", "Test"], check=True)
      subprocess.run(["git", "-C", str(root), "config", "user.email", "t@e"], check=True)
      subprocess.run(["git", "-C", str(root), "config", "commit.gpgsign", "false"], check=True)
      (root / "README").write_text("hi\n", encoding="utf-8")
      subprocess.run(["git", "-C", str(root), "add", "README"], check=True)
      subprocess.run(["git", "-C", str(root), "commit", "-m", "init"], check=True, stdout=subprocess.DEVNULL)

      log = Path(tmp) / "spinner.log"
      sigterm_flag = Path(tmp) / "sigterm"
      fake_spinner = root / "rust/bin/openpilot-spinner"
      fake_spinner.write_text(
        f"""#!/usr/bin/env bash
trap 'touch {sigterm_flag}; exit 0' TERM
printf 'ARGS:%s\\n' "$*" >> {log}
while IFS= read -r line; do printf '%s\\n' "$line" >> {log}; done
while true; do sleep 0.05; done
""",
        encoding="utf-8",
      )
      fake_spinner.chmod(0o755)

      fake_bin = Path(tmp) / "bin"
      fake_bin.mkdir()
      fake_curl = fake_bin / "curl"
      fake_curl.write_text("#!/usr/bin/env bash\nsleep 0.25\nexit 22\n", encoding="utf-8")
      fake_curl.chmod(0o755)

      script = f"set -uo pipefail\nDIR={str(root)!r}\n{fn_src}\nbootstrap_rust_runtime || true\n"
      env = dict(os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}", SSIKSSIK_BOOTSTRAP_SPINNER="1")
      res = subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True, timeout=10)
      self.assertEqual(res.returncode, 0, res.stderr)
      self.assertTrue(sigterm_flag.is_file(), "bootstrap spinner should exit cleanly on SIGTERM")
      spinner_log = log.read_text(encoding="utf-8")
      self.assertIn("--build", spinner_log)
      self.assertIn("Downloading runtime...", spinner_log)


if __name__ == "__main__":
  unittest.main()
