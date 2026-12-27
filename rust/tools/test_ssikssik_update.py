import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch  # noqa: TID251 - stdlib mocks for subprocess/scheduler tests

import pytest

from openpilot.system.manager.rust_update import EXIT_DETERMINISTIC, EXIT_LOCK_BUSY, EXIT_TRANSIENT, FAILED_STATE, RustUpdate
from rust.tools import ssikssik_runtime as runtime
from rust.tools import ssikssik_update as update


def test_dependencies(monkeypatch):
  monkeypatch.chdir(Path(__file__).resolve().parents[2])
  with patch.object(Path, "is_file", return_value=True):
    groups = update.installed("estimators")
  targets = update.binaries(groups)
  assert sum(map(len, groups.values())) == 29
  assert not update.affected(["rust/README.md", "rust/crates/ui-application/src/main.rs"], targets)
  assert update.affected(["rust/crates/soundd/src/policy.rs"], targets) == {Path("rust/bin/guidance/openpilot-soundd")}
  assert {p.name for p in update.affected(["rust/crates/ublox/src/lib.rs"], targets)} == {"openpilot-ubloxd", "openpilot-pigeond"}
  assert {p.name for p in update.affected(["rust/crates/ssikssik-services/src/obd/elm.rs"], targets)} == {"ssikssik-obdd"}
  old = '[[package]]\nname="dep"\nversion="1"\n[[package]]\nname="openpilot-navd"\nversion="1"\ndependencies=["dep"]'
  packages = update.changed_lock_packages(old, old.replace('version="1"', 'version="2"', 1))
  assert {p.name for p in update.affected([], targets, packages)} == {"openpilot-navd"}
  for name in ["rust/Cargo.lock", "opendbc_repo/opendbc/car/car.capnp", "rust/crates/cereal/build.rs"]:
    assert update.affected([name], targets) == set(targets)
  assert "openpilot-locationd" in {p.name for p in update.affected(["rednose_repo/rednose/helpers/ekf_sym.cc"], targets)}


def test_version_header_selects_only_installed_logger(monkeypatch):
  monkeypatch.chdir(Path(__file__).resolve().parents[2])
  with patch.object(Path, "is_file", return_value=True):
    targets = update.binaries(update.installed("estimators"))
  header = "openpilot/common/version.h"
  logger = Path("rust/bin/recording/openpilot-loggerd")
  assert update.affected([header], targets) == {logger}
  assert not update.affected([header + ".md"], targets)
  assert not update.affected([header], set(targets) - {logger})


@pytest.mark.parametrize(("source", "expected"), [
  ("openpilot/common/version.h", {"openpilot-camerad", "openpilot-encoderd", "openpilot-pandad", "openpilot-loggerd"}),
  ("opendbc_repo/opendbc/car/drive_profiles.json", {"openpilot-card", "openpilot-controlsd", "openpilot-plannerd", "openpilot-radard",
                                                    "openpilot-driving-modeld", "openpilot-selfdrived", "openpilot-ssikssik-man", "openpilot-ssikssik-server"}),
  ("openpilot/selfdrive/modeld/jetlink/cinque-v3.json", {"jetlinkd-rs", "openpilot-driving-modeld"}),
  ("openpilot/selfdrive/selfdrived/alerts_offroad.json", {"openpilot-selfdrived", "openpilot-updated", "openpilot-hardwared"}),
  ("openpilot/tools/replay/qcom_decoder.h", {"openpilot-encoderd"}),
  ("openpilot/system/loggerd/encoder/cluster_h264_encoder.cc", {"openpilot-encoderd"}),
  ("openpilot/system/hardware/tici/gsma_ci_bundle.pem", {"openpilot-lpa"}),
])
def test_compiled_inputs_select_owners_and_dependents(monkeypatch, source, expected):
  monkeypatch.chdir(Path(__file__).resolve().parents[2])
  targets = {Path("rust/bin") / name for name in expected | {"openpilot-logmessaged"}}
  assert {p.name for p in update.affected([source], targets)} == expected
  assert not update.affected([source + ".bak"], targets)


def test_parked_window_and_cancellation(monkeypatch, tmp_path):
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  state = SimpleNamespace(started=False, thermalStatus="green")
  panda = SimpleNamespace(ignitionLine=False, ignitionCan=False, controlsAllowed=False, pandaType="tres")
  class Messages(dict):
    valid = {"deviceState": True, "pandaStates": True}
    logMonoTime = {}

  sm = Messages(deviceState=state, pandaStates=[panda])
  scheduler = RustUpdate(tmp_path)

  def tick(t, head="a"):
    sm.logMonoTime = dict.fromkeys(sm.valid, t * 10**9)
    scheduler.update(sm, head, t)

  with patch("subprocess.Popen") as spawn, patch("os.killpg") as kill:
    spawn.return_value.poll.return_value = None
    tick(0)
    tick(9)
    panda.controlsAllowed = True
    tick(10)
    panda.controlsAllowed = False
    tick(12)
    tick(21)
    spawn.assert_not_called()
    tick(22)
    assert spawn.call_count == 1
    assert spawn.call_args.args[0][-2:] == ["prepare", "a"]
    panda.ignitionCan = True
    tick(23)
    kill.assert_called_once()
    panda.ignitionCan = False
    tick(30)
    tick(40)
    scheduler.update(sm, "a", 45)
    assert kill.call_count == 2
    tick(50)
    tick(60)
    tick(61, "b")
    assert kill.call_count == 3
    tick(71, "b")
    spawn.return_value.poll.return_value = 0
    tick(72, "b")
    tick(200, "b")
    assert spawn.call_count == 4


@pytest.mark.parametrize("interrupted", [False, True])
def test_return_to_prepared_checkout(monkeypatch, tmp_path, interrupted):
  monkeypatch.setenv("SSIKSSIK_RUST", "1")
  state = SimpleNamespace(started=False, thermalStatus="green")
  panda = SimpleNamespace(ignitionLine=False, ignitionCan=False, controlsAllowed=False, pandaType="tres")

  class Messages(dict):
    valid = {"deviceState": True, "pandaStates": True}

  sm = Messages(deviceState=state, pandaStates=[panda])
  scheduler = RustUpdate(tmp_path)

  def tick(t, head):
    sm.logMonoTime = dict.fromkeys(sm.valid, t * 10**9)
    scheduler.update(sm, head, t)

  with patch("subprocess.Popen") as spawn, patch("os.killpg") as kill:
    tick(0, "a")
    tick(10, "a")
    spawn.return_value.poll.return_value = 0
    tick(11, "a")
    assert scheduler.done == "a"
    spawn.return_value.poll.return_value = None
    tick(12, "b")
    if interrupted:
      tick(22, "b")  # prepare(b) may already have discarded pending(a)
      tick(23, "a")
      kill.assert_called_once()
      tick(32, "a")
      assert spawn.call_count == 2
      tick(33, "a")
      assert spawn.call_count == 3
      assert spawn.call_args.args[0][-2:] == ["prepare", "a"]
    else:
      tick(21, "a")
      tick(22, "b")
      assert spawn.call_count == 1  # a different checkout broke the parked window
      tick(32, "b")
      assert spawn.call_count == 2
      assert spawn.call_args.args[0][-2:] == ["prepare", "b"]


def git(*args):
  return subprocess.check_output(["git", "-c", "user.name=Test", "-c", "user.email=test@example.invalid", *args],
                                 text=True).strip()


def commit():
  git("commit", "-qm", "fixture")
  return git("rev-parse", "HEAD")


@pytest.fixture
def checkout(tmp_path, monkeypatch):
  monkeypatch.chdir(tmp_path)
  monkeypatch.setenv("SSIKSSIK_RUST", "1")
  monkeypatch.setattr(update.rt, "c4_variant", lambda: "20.8-ssikssik-bt2")
  monkeypatch.setattr(update.rt.platform, "system", lambda: "Linux")
  monkeypatch.setattr(update.rt.platform, "machine", lambda: "aarch64")
  original = update.rt.runtime_binaries
  monkeypatch.setattr(update.rt, "runtime_binaries", lambda root=tmp_path: original(root))
  monkeypatch.setattr(update.shutil, "disk_usage", lambda _: SimpleNamespace(free=20 * 1024**3))
  git("init", "-q", "-b", "local")
  update.BIN.mkdir(parents=True)
  update.CACHE.mkdir()
  Path("rust/.gitignore").write_text("/bin/\n/.pull/\n")
  sources = []
  outputs = []
  elf = b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00"
  for binary in update.rt.SERVICES.values():
    path = update.BIN / binary
    path.write_bytes(elf + b"old")
    path.chmod(0o755)
    outputs.append(path)
    folder = Path("rust/crates") / binary
    folder.mkdir(parents=True)
    (folder / "Cargo.toml").write_text(f'[package]\nname="{binary}"\n[dependencies]\ncereal={{path="../cereal"}}\n')
    sources.append(folder / "main.rs")
    sources[-1].write_text("first")
  for name in update.rt.SCHEMAS:
    path = Path(name)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("schema")
  git("add", "--", "rust/.gitignore", "rust/crates", *update.rt.SCHEMAS)
  manifest = update.BIN / update.MANIFEST
  manifest.write_text("".join(f"{update.digest(p)}  {p}\n" for p in [*outputs, *map(Path, update.rt.SCHEMAS)]))
  update.write(update.CACHE / "last.json", {"head": commit(), "receipts": update.receipts(update.installed("1"))})
  git("switch", "-qc", "incoming")
  sources[0].write_text("second")
  git("add", "--", str(sources[0]))
  head = commit()
  git("switch", "-q", "local")
  git("pull", "--ff-only", "-q", ".", "incoming")
  assert git("rev-parse", "HEAD") == head

  def build(targets, stage):
    assert targets == {outputs[0]: "services"}
    new = stage / outputs[0]
    new.unlink()
    new.write_bytes(elf + b"new")
    new.chmod(0o755)

  monkeypatch.setattr(update, "build", build)
  run = subprocess.run
  monkeypatch.setattr(subprocess, "run", lambda args, **kw: SimpleNamespace(returncode=0, stdout="", stderr="")
                      if args[0] == "ldd" else run(args, **kw))

  def swap(a, b):
    tmp = tmp_path / "exchange"
    a.rename(tmp)
    b.rename(a)
    tmp.rename(b)
  if update.sys.platform != "linux":
    monkeypatch.setattr(update, "exchange", swap)
  return head, sources, outputs


def test_prepare_then_activate(checkout):
  head, _, outputs = checkout
  inode = outputs[1].stat().st_ino
  update.prepare(head, "1")
  assert outputs[0].read_bytes().endswith(b"old")
  update.activate("1")
  assert outputs[0].read_bytes().endswith(b"new")
  assert outputs[1].stat().st_ino == inode
  assert (update.CACHE / "previous" / outputs[0]).read_bytes().endswith(b"old")
  update.prepare(head, "1")
  assert not (update.CACHE / "pending").exists()


@pytest.mark.parametrize("source", ["openpilot/common/version.h", "openpilot/selfdrive/modeld/jetlink/cinque-v3.json",
                                    "openpilot/selfdrive/selfdrived/alerts_offroad.json"])
def test_uncommitted_build_input_blocks_update(checkout, source):
  _, _, outputs = checkout
  source = Path(source)
  source.parent.mkdir(parents=True, exist_ok=True)
  source.write_text("committed\n")
  git("add", "--", str(source))
  head = commit()
  update.prepare(head, "1")
  source.write_text("uncommitted\n")
  with pytest.raises(ValueError, match="dirty build inputs"):
    update.activate("1")
  assert all(p.read_bytes().endswith(b"old") for p in outputs)
  with pytest.raises(ValueError, match="dirty build inputs"):
    update.prepare(head, "1")


@pytest.mark.parametrize("fault", ["compile", "hash", "ldd", "dirty", "moved", "refresh", "rollback"])
def test_failures_leave_live_files(checkout, monkeypatch, fault):
  head, sources, outputs = checkout
  before = {p: update.digest(p) for p in update.BIN.iterdir()}
  if fault == "compile":
    monkeypatch.setattr(update, "build", Mock(side_effect=ValueError("build")))
  if fault == "dirty":
    sources[0].write_text("uncommitted")
  if fault == "ldd":
    run = subprocess.run
    monkeypatch.setattr(subprocess, "run", lambda args, **kw: SimpleNamespace(returncode=0, stdout="undefined symbol", stderr="")
                        if args[0] == "ldd" else run(args, **kw))
  if fault == "refresh":
    monkeypatch.setattr(update, "refresh", lambda *a: None)
  with pytest.raises(ValueError):
    update.prepare(head, "1")
    if fault == "hash":
      (update.CACHE / "pending" / outputs[0]).write_bytes(b"bad")
    if fault == "moved":
      git("commit", "--allow-empty", "-qm", "new target")
    if fault == "rollback":
      monkeypatch.setattr(update, "write", Mock(side_effect=ValueError("full")))
    update.activate("1")
  assert before == {p: update.digest(p) for p in update.BIN.iterdir()}


def test_interrupted_replacement_requires_repreparing_old_target(checkout, monkeypatch):
  head, _, outputs = checkout
  update.prepare(head, "1")
  git("switch", "-qc", "other")
  git("commit", "--allow-empty", "-qm", "other target")
  with monkeypatch.context() as m:
    m.setattr(update, "build", Mock(side_effect=InterruptedError))
    with pytest.raises(InterruptedError):
      update.prepare(git("rev-parse", "HEAD"), "1")
  git("switch", "-q", "local")
  assert not (update.CACHE / "pending").exists()
  assert all(p.read_bytes().endswith(b"old") for p in outputs)
  update.prepare(head, "1")
  update.activate("1")
  assert outputs[0].read_bytes().endswith(b"new")
  assert set(update.rt.runtime_binaries()) == set(update.rt.SERVICES)


def test_documentation_pull_skips_compile(checkout, monkeypatch):
  head, _, _ = checkout
  update.prepare(head, "1")
  update.activate("1")
  Path("README.md").write_text("doc only")
  git("add", "--", "README.md")
  build = Mock()
  monkeypatch.setattr(update, "build", build)
  update.prepare(commit(), "1")
  build.assert_not_called()
  assert not (update.CACHE / "pending").exists()


def test_modified_candidate_is_rebuilt(checkout):
  head, _, outputs = checkout
  update.prepare(head, "1")
  (update.CACHE / "pending" / outputs[0]).write_bytes(b"bad")
  update.prepare(head, "1")
  update.activate("1")
  assert outputs[0].read_bytes().endswith(b"new")


def test_disallowed_or_missing_rust_profile(tmp_path):
  with patch.dict("os.environ", SSIKSSIK_RUST=""):
    RustUpdate(tmp_path).update(None, "a", 1)


def test_activation_is_under_boot_lock_before_manager():
  root = Path(__file__).resolve().parents[2]
  script = (root / "launch_chffrplus.sh").read_text()
  launch = script[script.index("function launch {"):]
  activate = launch.index("-m rust.tools.ssikssik_update activate")
  assert launch.index("export CARROT_BOOT_LOCK_FD=9") < launch.index('run_startup_command ./build.py') < activate
  assert activate < launch.index("run_startup_command start_manager")


def test_activation_rejects_wrong_lock(checkout, monkeypatch, tmp_path):
  monkeypatch.setattr(update.sys, "argv", ["test", "activate"])
  lock = tmp_path / "real_lock"
  lock.touch()
  monkeypatch.setattr(update, "LOCK_PATH", str(lock))
  with (tmp_path / "other_lock").open("wb") as wrong:
    monkeypatch.setenv("CARROT_BOOT_LOCK_FD", str(wrong.fileno()))
    with pytest.raises(ValueError, match="wrong boot lock"):
      update.main()


@pytest.mark.parametrize("damage", ["truncated", "missing", "empty", "wrong type", "partial"])
def test_broken_ready_cannot_skip_checks_and_is_rebuilt(checkout, monkeypatch, damage):
  import json
  head, _, outputs = checkout
  update.prepare(head, "1")
  ready = update.CACHE / "pending/ready.json"
  data = json.loads(ready.read_text())
  if damage == "truncated":
    ready.write_text("{")
  elif damage == "missing":
    ready.unlink()
  else:
    if damage == "empty":
      data["files"] = {}
    elif damage == "wrong type":
      data["files"] = []
    else:
      del data["before"]
    update.write(ready, data)
  with pytest.raises((ValueError, FileNotFoundError)):
    update.activate("1")
  assert outputs[0].read_bytes().endswith(b"old")
  build = Mock(wraps=update.build)
  monkeypatch.setattr(update, "build", build)
  update.prepare(head, "1")
  build.assert_called_once()
  update.activate("1")
  assert outputs[0].read_bytes().endswith(b"new")


@pytest.mark.parametrize("damage", ["{", "[]", '{}', '{"head": [], "receipts": null}'])
def test_invalid_last_requires_full_rebuild(checkout, damage):
  head, _, outputs = checkout
  (update.CACHE / "last.json").write_text(damage)
  groups = update.installed("1")
  assert update.changes(head, groups, update.receipts(groups)) == set(outputs)


def test_interrupted_build_then_low_space(checkout, monkeypatch):
  head, _, outputs = checkout
  stage = update.CACHE / "building"
  stage.mkdir()
  (stage / "partial").write_bytes(b"partial")
  with monkeypatch.context() as m:
    m.setattr(update.shutil, "disk_usage", lambda _: SimpleNamespace(free=6 * 1024**3 - 1))
    with pytest.raises(ValueError, match="6 GiB"):
      update.prepare(head, "1")
  assert not stage.exists() and not (update.CACHE / "pending").exists()
  assert all(p.read_bytes().endswith(b"old") for p in outputs)
  update.prepare(head, "1")
  update.activate("1")
  assert set(update.rt.runtime_binaries()) == set(update.rt.SERVICES)


def test_schema_change_rebuilds_installed_group(checkout, monkeypatch):
  _, _, outputs = checkout
  schema = Path(update.rt.SCHEMAS[0])
  schema.write_text("new schema")
  git("add", "--", str(schema))
  def build(targets, stage):
    assert set(targets) == set(outputs)
    for path in targets:
      new = stage / path
      data = new.read_bytes()
      new.unlink()
      new.write_bytes(data + b"schema2")
      new.chmod(0o755)
  monkeypatch.setattr(update, "build", build)
  update.prepare(commit(), "1")
  assert all(p.read_bytes().endswith(b"old") for p in outputs)
  update.activate("1")
  assert set(update.rt.runtime_binaries()) == set(update.rt.SERVICES)
  assert all(p.read_bytes().endswith(b"schema2") for p in outputs)


@pytest.mark.parametrize("fault", ["before_receipt", "after_receipt", "prepare_again", "corrupt", "backup_changed"])
def test_interrupted_activation(checkout, fault):
  head, _, outputs = checkout
  update.prepare(head, "1")
  pending = update.CACHE / "pending"
  update.exchange(update.BIN, pending / update.BIN)
  live = outputs[0].stat().st_ino
  if fault == "after_receipt":
    update.write(update.CACHE / "last.json", {"head": head, "receipts": update.receipts(update.installed("1"))})
  if fault == "prepare_again":
    update.prepare(head, "1")
  if fault in ("corrupt", "backup_changed"):
    if fault == "corrupt":
      outputs[0].write_bytes(b"bad")
    else:
      (pending / update.BIN / update.MANIFEST).write_bytes(b"bad")
    with pytest.raises(ValueError):
      update.activate("1")
    assert (pending / outputs[0]).read_bytes().endswith(b"old")
    return
  update.activate("1")
  assert outputs[0].stat().st_ino == live
  assert (update.CACHE / "previous" / outputs[0]).read_bytes().endswith(b"old")
  assert not pending.exists()
  assert not update.changes(head, update.installed("1"), update.receipts(update.installed("1")))


def test_peripheral_asset_change_refreshes_manifest_and_preserves_lib_guard(tmp_path, monkeypatch):
  monkeypatch.chdir(tmp_path)
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  monkeypatch.setattr(update.rt, "c4_variant", lambda: "20.8-ssikssik-bt2")
  monkeypatch.setattr(update.rt.platform, "system", lambda: "Linux")
  monkeypatch.setattr(update.rt.platform, "machine", lambda: "aarch64")
  original = update.rt.runtime_binaries
  monkeypatch.setattr(update.rt, "runtime_binaries", lambda root=tmp_path: original(root))
  monkeypatch.setattr(update.shutil, "disk_usage", lambda _: SimpleNamespace(free=20 * 1024**3))
  run = subprocess.run
  monkeypatch.setattr(subprocess, "run", lambda args, **kw: SimpleNamespace(returncode=0, stdout="", stderr="")
                      if args[0] == "ldd" else run(args, **kw))
  if update.sys.platform != "linux":
    def swap(a, b):
      tmp = tmp_path / "exchange"
      a.rename(tmp)
      b.rename(a)
      tmp.rename(b)
    monkeypatch.setattr(update, "exchange", swap)

  git("init", "-q", "-b", "local")
  Path("rust/.gitignore").parent.mkdir(parents=True, exist_ok=True)
  Path("rust/.gitignore").write_text("/bin/\n/.pull/\n")
  for name in update.rt.SCHEMAS:
    p = Path(name)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(f"schema {name}")
  ccnc_services, _, ccnc_assets = update.rt.PERIPHERALS["ccnc"]
  for asset in ccnc_assets:
    p = Path(asset)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(f"v1 {asset}")
  Path("rust/Cargo.lock").write_text("")
  git("add", "--", "rust/.gitignore", "rust/Cargo.lock", *update.rt.SCHEMAS, *ccnc_assets)

  elf = b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00"

  def write_bundle(folder, bins, extra_files=()):
    folder.mkdir(parents=True, exist_ok=True)
    lines = []
    for name in bins:
      crate = Path("rust/crates") / name
      if not crate.exists():
        crate.mkdir(parents=True)
        (crate / "Cargo.toml").write_text(f'[package]\nname="{name}"\n')
      target = folder / name
      target.write_bytes(elf + name.encode() + b"v1")
      target.chmod(0o755)
      lines.append(f"{update.digest(target)}  {target}\n")
    for rel in extra_files:
      lines.append(f"{update.digest(Path(rel))}  {rel}\n")
    manifest = folder / update.MANIFEST
    manifest.write_text("".join(lines), encoding="ascii")
    return update.digest(manifest)

  base = update.BIN / "estimators"
  base_bins = [*(update.rt.SERVICES | update.rt.PROFILES["estimators"]).values(), update.rt.CHILD]
  write_bundle(base, base_bins, update.rt.SCHEMAS)
  ublox = base / "openpilot-ubloxd"
  Path("rust/crates/openpilot-ubloxd").mkdir(parents=True, exist_ok=True)
  Path("rust/crates/openpilot-ubloxd/Cargo.toml").write_text('[package]\nname="openpilot-ubloxd"\n')
  ublox.write_bytes(elf + b"ubloxv1")
  ublox.chmod(0o755)
  support_pin = write_bundle(update.BIN / "support", [*update.rt.SUPPORT.values(), update.rt.CHILD], update.rt.SCHEMAS)
  guidance_pin = write_bundle(update.BIN / "guidance", list(update.rt.GUIDANCE.values()), update.rt.SCHEMAS)
  ccnc_libs = []
  for lib_name in update.rt.OPENCV:
    lib = update.BIN / "ccnc" / "lib" / lib_name
    lib.parent.mkdir(parents=True, exist_ok=True)
    lib.write_bytes(elf + lib_name.encode() + b"v1")
    ccnc_libs.append(str(lib))
  ccnc_bin_name = next(iter(ccnc_services.values()))
  ccnc_pin = write_bundle(update.BIN / "ccnc", list(ccnc_services.values()), (*ccnc_assets, *ccnc_libs, *update.rt.SCHEMAS))
  git("add", "--", "rust/crates")

  schema_key = hashlib.sha256(
    "\n".join(f"{update.digest(Path(name))}  {name}" for name in update.rt.SCHEMAS).encode("ascii")
  ).hexdigest()
  ublox_pin = update.digest(ublox)
  addons = {schema_key: {"ccnc": ccnc_pin}}
  monkeypatch.setattr(update.rt, "UBLOX_DECODER_SHA256", ublox_pin)
  monkeypatch.setattr(update.rt, "UBLOX_SCHEMA_HASHES", {schema_key})
  monkeypatch.setattr(update.rt, "SUPPORT_MANIFEST_SHA256", support_pin)
  monkeypatch.setattr(update.rt, "GUIDANCE_MANIFEST_SHA256", guidance_pin)
  monkeypatch.setattr(update.rt, "PULL_ADDONS", addons)

  base_head = commit()
  groups = update.installed("estimators")
  update.CACHE.mkdir(parents=True, exist_ok=True)
  update.write(update.CACHE / "last.json", {"head": base_head, "receipts": update.receipts(groups)})

  changed_asset = Path(ccnc_assets[0])
  changed_asset.write_text("v2 asset")
  git("add", "--", str(changed_asset))
  new_head = commit()

  def build(targets, stage):
    assert targets == {update.BIN / "ccnc" / ccnc_bin_name: "ccnc"}
    for path in targets:
      out = stage / path
      out.unlink()
      out.write_bytes(elf + b"ccncv2")
      out.chmod(0o755)
  monkeypatch.setattr(update, "build", build)

  expected_lines = []
  for line in (update.BIN / "ccnc" / update.MANIFEST).read_text("ascii").splitlines():
    old, name = line.split("  ", 1)
    if name == str(update.BIN / "ccnc" / ccnc_bin_name):
      old = hashlib.sha256(elf + b"ccncv2").hexdigest()
    elif name == str(changed_asset):
      old = update.digest(changed_asset)
    expected_lines.append(f"{old}  {name}\n")
  addons[schema_key]["ccnc"] = hashlib.sha256("".join(expected_lines).encode("ascii")).hexdigest()

  update.prepare(new_head, "estimators")
  update.activate("estimators")
  assert (update.BIN / "ccnc" / ccnc_bin_name).read_bytes() == elf + b"ccncv2"

  # Native library tampering must never be blessed by refresh().
  Path(ccnc_libs[0]).write_bytes(elf + b"tampered")
  changed_asset.write_text("v3 asset")
  git("add", "--", str(changed_asset))
  tampered_head = commit()
  with pytest.raises(ValueError, match="ccnc_lane_type"):
    update.prepare(tampered_head, "estimators")


def test_stop_reaps_killed_child_process_group(tmp_path):
  scheduler = RustUpdate(tmp_path)
  proc = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"], start_new_session=True)
  scheduler.job = proc
  scheduler.stop()
  assert scheduler.job is None
  assert proc.returncode == -signal.SIGKILL
  with pytest.raises(ChildProcessError):
    os.waitpid(proc.pid, os.WNOHANG)


def test_repo_lock_contention_schedules_30s_retry(monkeypatch, tmp_path):
  monkeypatch.setenv("SSIKSSIK_RUST", "1")
  state = SimpleNamespace(started=False, thermalStatus="green")
  panda = SimpleNamespace(ignitionLine=False, ignitionCan=False, controlsAllowed=False, pandaType="tres")
  class Messages(dict):
    valid = {"deviceState": True, "pandaStates": True}
    logMonoTime = {}
  sm = Messages(deviceState=state, pandaStates=[panda])
  scheduler = RustUpdate(tmp_path)

  def tick(t, head="a"):
    sm.logMonoTime = dict.fromkeys(sm.valid, t * 10**9)
    scheduler.update(sm, head, t)

  with patch("subprocess.Popen") as spawn:
    spawn.return_value.poll.return_value = None
    tick(0)
    tick(10)
    assert spawn.call_count == 1
    spawn.return_value.poll.return_value = 75
    tick(11)
    assert scheduler.retry == 41
    assert scheduler.failed is None
    assert not (tmp_path / FAILED_STATE).exists()
    tick(40.9)
    assert spawn.call_count == 1
    spawn.return_value.poll.return_value = None
    tick(41)
    assert spawn.call_count == 2


def _parked_scheduler(tmp_path):
  state = SimpleNamespace(started=False, thermalStatus="green")
  panda = SimpleNamespace(ignitionLine=False, ignitionCan=False, controlsAllowed=False, pandaType="tres")

  class Messages(dict):
    valid = {"deviceState": True, "pandaStates": True}
    logMonoTime = {}

  sm = Messages(deviceState=state, pandaStates=[panda])
  scheduler = RustUpdate(tmp_path)

  def tick(t, head="a"):
    sm.logMonoTime = dict.fromkeys(sm.valid, t * 10**9)
    scheduler.update(sm, head, t)

  return scheduler, state, sm, tick


@pytest.mark.parametrize("code", [101, EXIT_DETERMINISTIC, 1, 2])
def test_deterministic_failure_stops_retrying_same_head_until_head_changes(monkeypatch, tmp_path, code):
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  scheduler, state, sm, tick = _parked_scheduler(tmp_path)

  with patch("subprocess.Popen") as spawn:
    spawn.return_value.poll.return_value = None
    tick(0, "a")
    tick(10, "a")
    assert spawn.call_count == 1
    spawn.return_value.poll.return_value = code
    tick(11, "a")
    assert scheduler.failed == "a"
    assert scheduler.failed_code == code
    assert (tmp_path / FAILED_STATE).is_file()
    # Must never retry the same head across 30-min intervals or onroad/offroad cycles.
    for t in (12, 1811, 3611, 86400):
      tick(t, "a")
    state.started = True
    tick(90000, "a")
    state.started = False
    tick(90100, "a")
    tick(90200, "a")
    assert spawn.call_count == 1

    # Persisted failure state also suppresses retries after a manager restart on the same head.
    restarted = RustUpdate(tmp_path)
    for t in (0, 10, 1810, 3610):
      sm.logMonoTime = dict.fromkeys(sm.valid, t * 10**9)
      restarted.update(sm, "a", t)
    assert restarted.failed == "a"
    assert spawn.call_count == 1

    # Changing HEAD resumes building immediately after the normal 10 s parked window.
    spawn.return_value.poll.return_value = None
    tick(90300, "b")
    tick(90309, "b")
    assert spawn.call_count == 1
    tick(90310, "b")
    assert spawn.call_count == 2
    assert spawn.call_args.args[0][-2:] == ["prepare", "b"]
    spawn.return_value.poll.return_value = 0
    tick(90311, "b")
    assert scheduler.done == "b"
    assert scheduler.failed is None
    assert not (tmp_path / FAILED_STATE).exists()


def test_deterministic_failure_manual_refresh_and_stamp_invalidation(monkeypatch, tmp_path):
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  manifest = tmp_path / "rust/bin/estimators/ssikssik-services.sha256"
  manifest.parent.mkdir(parents=True)
  manifest.write_text("v1\n")
  scheduler, _, sm, tick = _parked_scheduler(tmp_path)

  with patch("subprocess.Popen") as spawn:
    spawn.return_value.poll.return_value = None
    tick(0, "a")
    tick(10, "a")
    spawn.return_value.poll.return_value = 101
    tick(11, "a")
    assert spawn.call_count == 1
    assert (tmp_path / FAILED_STATE).is_file()

    # Removing failed.json manually un-pauses the running scheduler on the same head.
    (tmp_path / FAILED_STATE).unlink()
    spawn.return_value.poll.return_value = None
    tick(12, "a")
    assert spawn.call_count == 2
    spawn.return_value.poll.return_value = EXIT_DETERMINISTIC
    tick(13, "a")
    assert scheduler.failed == "a"

    # Explicit refresh() clears failure state even if disk persistence failed.
    scheduler._failed_persisted = False
    tick(14, "a")
    assert spawn.call_count == 2
    scheduler.refresh()
    spawn.return_value.poll.return_value = None
    tick(15, "a")
    assert spawn.call_count == 3
    spawn.return_value.poll.return_value = 101
    tick(16, "a")
    assert (tmp_path / FAILED_STATE).is_file()

    # Deploying a new prebuilt bundle invalidates the persisted stamp on restart.
    manifest.write_text("v2-prebuilt\n")
    restarted = RustUpdate(tmp_path)
    spawn.return_value.poll.return_value = None
    for t in (0, 10):
      sm.logMonoTime = dict.fromkeys(sm.valid, t * 10**9)
      restarted.update(sm, "a", t)
    assert spawn.call_count == 4


def test_transient_failure_retries_after_backoff(monkeypatch, tmp_path):
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  scheduler, _, _, tick = _parked_scheduler(tmp_path)

  with patch("subprocess.Popen") as spawn:
    spawn.return_value.poll.return_value = None
    tick(0, "a")
    tick(10, "a")
    assert spawn.call_count == 1
    spawn.return_value.poll.return_value = EXIT_TRANSIENT
    tick(11, "a")
    assert scheduler.failed is None
    assert not (tmp_path / FAILED_STATE).exists()
    assert scheduler.retry == 1811
    tick(1810.9, "a")
    assert spawn.call_count == 1
    spawn.return_value.poll.return_value = None
    tick(1811, "a")
    assert spawn.call_count == 2


@pytest.mark.parametrize("code", [-signal.SIGKILL, -signal.SIGTERM])
def test_signal_exit_retries_as_transient_without_latching_failed_state(monkeypatch, tmp_path, code):
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  scheduler, _, sm, tick = _parked_scheduler(tmp_path)

  with patch("subprocess.Popen") as spawn:
    spawn.return_value.poll.return_value = None
    tick(0, "a")
    tick(10, "a")
    assert spawn.call_count == 1
    spawn.return_value.poll.return_value = code
    tick(11, "a")
    assert scheduler.failed is None
    assert scheduler.failed_code is None
    assert not (tmp_path / FAILED_STATE).exists()
    assert scheduler.retry == 1811
    tick(1810.9, "a")
    assert spawn.call_count == 1
    spawn.return_value.poll.return_value = None
    tick(1811, "a")
    assert spawn.call_count == 2

    # Legacy persisted negative signal code must not suppress retries on restart.
    failed_path = tmp_path / FAILED_STATE
    failed_path.parent.mkdir(parents=True, exist_ok=True)
    failed_path.write_text(json.dumps({
      "head": "a", "mode": "estimators", "code": code, "stamp": scheduler._install_stamp(),
    }))
    restarted = RustUpdate(tmp_path)
    for t in (0, 10):
      sm.logMonoTime = dict.fromkeys(sm.valid, t * 10**9)
      restarted.update(sm, "a", t)
    assert restarted.failed is None
    assert spawn.call_count == 3


def test_fast_path_rechecks_install_stamp_without_restart(monkeypatch, tmp_path):
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  manifest = tmp_path / "rust/bin/estimators/ssikssik-services.sha256"
  manifest.parent.mkdir(parents=True)
  manifest.write_text("v1\n")
  scheduler, _, sm, tick = _parked_scheduler(tmp_path)

  with patch("subprocess.Popen") as spawn:
    spawn.return_value.poll.return_value = None
    tick(0, "a")
    tick(10, "a")
    assert spawn.call_count == 1
    spawn.return_value.poll.return_value = 101
    tick(11, "a")
    assert scheduler.failed == "a"
    assert (tmp_path / FAILED_STATE).is_file()

    # Unchanged install stamp stays paused in the in-memory fast path.
    tick(12, "a")
    assert spawn.call_count == 1

    # Updating the prebuilt bundle invalidates the fast path without restarting manager.
    manifest.write_text("v2-prebuilt\n")
    spawn.return_value.poll.return_value = None
    tick(13, "a")
    assert spawn.call_count == 2
    assert scheduler.failed is None
    assert not (tmp_path / FAILED_STATE).exists()

    # Persisted failure loaded on restart also rechecks _install_stamp() in the fast path.
    spawn.return_value.poll.return_value = 101
    tick(14, "a")
    assert (tmp_path / FAILED_STATE).is_file()
    restarted = RustUpdate(tmp_path)
    for t in (0, 10, 11):
      sm.logMonoTime = dict.fromkeys(sm.valid, t * 10**9)
      restarted.update(sm, "a", t)
    assert restarted.failed == "a"
    assert spawn.call_count == 2

    manifest.write_text("v3-prebuilt-longer\n")
    spawn.return_value.poll.return_value = None
    sm.logMonoTime = dict.fromkeys(sm.valid, 12 * 10**9)
    restarted.update(sm, "a", 12)
    assert spawn.call_count == 3
    assert restarted.failed is None


@pytest.mark.parametrize(("exc", "expected"), [
  (update.RepoBusyError("busy"), EXIT_LOCK_BUSY),
  (update.TransientUpdateError("less than 6 GiB"), EXIT_TRANSIENT),
  (subprocess.CalledProcessError(EXIT_TRANSIENT, ["bash", "rust/tools/ssikssik_build.sh", "offline"]), EXIT_TRANSIENT),
  (subprocess.CalledProcessError(EXIT_LOCK_BUSY, ["bash", "rust/tools/ssikssik_build.sh", "offline"]), EXIT_LOCK_BUSY),
  (subprocess.CalledProcessError(101, ["bash", "rust/tools/ssikssik_build.sh", "offline"]), 101),
  (subprocess.TimeoutExpired(["ldd"], 10), EXIT_TRANSIENT),
  (update.DeterministicUpdateError("pin mismatch"), EXIT_DETERMINISTIC),
  (OSError("temporary io"), EXIT_TRANSIENT),
  (RuntimeError("unexpected"), EXIT_DETERMINISTIC),
])
def test_cli_exit_code_classification(monkeypatch, exc, expected):
  monkeypatch.setattr(update, "main", Mock(side_effect=exc))
  assert update.cli() == expected


def test_verify_pin_mismatch_reports_mismatched_bundle_and_is_deterministic(tmp_path, monkeypatch):
  monkeypatch.chdir(tmp_path)
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  monkeypatch.setattr(update.rt, "c4_variant", lambda: "20.8-ssikssik-bt2")
  monkeypatch.setattr(update.rt.platform, "system", lambda: "Linux")
  monkeypatch.setattr(update.rt.platform, "machine", lambda: "aarch64")
  original = update.rt.runtime_binaries
  monkeypatch.setattr(update.rt, "runtime_binaries", lambda root=tmp_path: original(root))
  monkeypatch.setattr(update.shutil, "disk_usage", lambda _: SimpleNamespace(free=20 * 1024**3))
  run = subprocess.run
  monkeypatch.setattr(subprocess, "run", lambda args, **kw: SimpleNamespace(returncode=0, stdout="", stderr="")
                      if args[0] == "ldd" else run(args, **kw))

  git("init", "-q", "-b", "local")
  Path("rust/.gitignore").parent.mkdir(parents=True, exist_ok=True)
  Path("rust/.gitignore").write_text("/bin/\n/.pull/\n")
  for name in update.rt.SCHEMAS:
    p = Path(name)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(f"schema {name}")
  Path("rust/Cargo.lock").write_text("")
  git("add", "--", "rust/.gitignore", "rust/Cargo.lock", *update.rt.SCHEMAS)

  elf = b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00"

  def write_bundle(folder, bins):
    folder.mkdir(parents=True, exist_ok=True)
    lines = []
    for name in bins:
      crate = Path("rust/crates") / name
      if not crate.exists():
        crate.mkdir(parents=True)
        (crate / "Cargo.toml").write_text(f'[package]\nname="{name}"\n')
      target = folder / name
      target.write_bytes(elf + name.encode() + b"v1")
      target.chmod(0o755)
      lines.append(f"{update.digest(target)}  {target}\n")
    for rel in update.rt.SCHEMAS:
      lines.append(f"{update.digest(Path(rel))}  {rel}\n")
    manifest = folder / update.MANIFEST
    manifest.write_text("".join(lines), encoding="ascii")
    return update.digest(manifest)

  base = update.BIN / "estimators"
  write_bundle(base, [*(update.rt.SERVICES | update.rt.PROFILES["estimators"]).values(), update.rt.CHILD])
  ublox = base / "openpilot-ubloxd"
  Path("rust/crates/openpilot-ubloxd").mkdir(parents=True, exist_ok=True)
  Path("rust/crates/openpilot-ubloxd/Cargo.toml").write_text('[package]\nname="openpilot-ubloxd"\n')
  ublox.write_bytes(elf + b"ubloxv1")
  ublox.chmod(0o755)
  support_pin = write_bundle(update.BIN / "support", [*update.rt.SUPPORT.values(), update.rt.CHILD])
  guidance_pin = write_bundle(update.BIN / "guidance", list(update.rt.GUIDANCE.values()))
  git("add", "--", "rust/crates")

  schema_key = hashlib.sha256(
    "\n".join(f"{update.digest(Path(name))}  {name}" for name in update.rt.SCHEMAS).encode("ascii")
  ).hexdigest()
  monkeypatch.setattr(update.rt, "UBLOX_DECODER_SHA256", update.digest(ublox))
  monkeypatch.setattr(update.rt, "UBLOX_SCHEMA_HASHES", {schema_key})
  monkeypatch.setattr(update.rt, "SUPPORT_MANIFEST_SHA256", support_pin)
  monkeypatch.setattr(update.rt, "GUIDANCE_MANIFEST_SHA256", guidance_pin)
  monkeypatch.setattr(update.rt, "PULL_ADDONS", {schema_key: {}})

  base_head = commit()
  groups = update.installed("estimators")
  update.CACHE.mkdir(parents=True, exist_ok=True)
  update.write(update.CACHE / "last.json", {"head": base_head, "receipts": update.receipts(groups)})

  src = Path("rust/crates/openpilot-navd/main.rs")
  src.write_text("v2")
  git("add", "--", str(src))
  new_head = commit()

  def build(targets, stage):
    for path in targets:
      out = stage / path
      out.unlink()
      out.write_bytes(elf + b"crt-drift-different-hash")
      out.chmod(0o755)

  monkeypatch.setattr(update, "build", build)
  with pytest.raises(update.DeterministicUpdateError, match=r"mismatched pins: guidance"):
    update.prepare(new_head, "estimators")


def test_prepare_cleans_orphan_x264_stage_and_clears_failed_state(checkout):
  head, _, _ = checkout
  orphan = update.CACHE / "store/.x264.orphan"
  orphan.mkdir(parents=True)
  (orphan / "libx264.so.164").write_bytes(b"stale")
  failed = update.CACHE / FAILED_STATE.name
  failed.write_text(json.dumps({"head": head, "mode": "1", "code": 101, "stamp": {}}))
  update.prepare(head, "1")
  assert not orphan.exists()
  assert not failed.exists()


def test_toolchain_x264_pin_matches_runtime():
  root = Path(__file__).resolve().parents[2]
  result = subprocess.run(
    ["bash", "-c", 'source "$1" && printf "%s" "$SSIKSSIK_X264_SHA256"', "_", str(root / "rust/tools/ssikssik_toolchain.sh")],
    check=True, capture_output=True, text=True,
  )
  assert result.stdout == runtime.X264_FILES["lib/libx264.so.164"][1]


def test_toolchain_fetch_failure_returns_transient_exit_69(tmp_path):
  root = Path(__file__).resolve().parents[2]
  fake_bin = tmp_path / "bin"
  fake_bin.mkdir()
  fake_curl = fake_bin / "curl"
  fake_curl.write_text("#!/usr/bin/env bash\nexit 6\n")
  fake_curl.chmod(0o755)
  env = dict(os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}")
  result = subprocess.run(
    ["bash", "-euo", "pipefail", "-c",
     'source "$1"; ssikssik_fetch 10 "https://example.invalid/sdk" "$2"',
     "_", str(root / "rust/tools/ssikssik_toolchain.sh"), str(tmp_path / "out")],
    env=env, capture_output=True, text=True,
  )
  assert result.returncode == EXIT_TRANSIENT
  assert "Transient download failure (curl exit 6)" in result.stderr


def test_stage_x264_sources_priority_and_rejects_corrupt_or_symlink(tmp_path):
  root = Path(__file__).resolve().parents[2]
  toolchain = root / "rust/tools/ssikssik_toolchain.sh"
  good_bytes = b"\x7fELF-synthetic-libx264-verified"
  good_sha = hashlib.sha256(good_bytes).hexdigest()

  def run_stage(sdk_dir, repo_dir, store_dir, *, required=1, extra_env=None):
    env = dict(os.environ, SSIKSSIK_SYSTEM_X264=str(tmp_path / "missing-sys-x264"))
    if extra_env:
      env.update(extra_env)
    script = "\n".join([
      'source "$1"',
      'SSIKSSIK_X264_SHA256="$2"',
      'ssikssik_stage_x264 "$3" "$4" "$5" "$6"',
      'printf "%s" "$SSIKSSIK_X264_STAGE_DIR"',
    ])
    return subprocess.run(
      ["bash", "-euo", "pipefail", "-c", script, "_", str(toolchain), good_sha,
       str(sdk_dir), str(repo_dir), str(store_dir), str(required)],
      env=env, capture_output=True, text=True,
    )

  # (a) Valid SDK-bundled copy requires no extra stage dir; corrupt/symlinked SDK copy fails hard.
  sdk, repo, store = tmp_path / "a_sdk", tmp_path / "a_repo", tmp_path / "a_store"
  (sdk / "ffmpeg/lib").mkdir(parents=True)
  store.mkdir()
  sdk_lib = sdk / "ffmpeg/lib/libx264.so.164"
  sdk_lib.write_bytes(good_bytes)
  res = run_stage(sdk, repo, store)
  assert res.returncode == 0 and res.stdout == ""

  (repo / "rust/bin/recording/lib").mkdir(parents=True)
  (repo / "rust/bin/recording/lib/libx264.so.164").write_bytes(good_bytes)
  sdk_lib.write_bytes(b"corrupt")
  res = run_stage(sdk, repo, store)
  assert res.returncode != 0 and "Refusing unverified" in res.stderr

  sdk_lib.unlink()
  sdk_lib.symlink_to(repo / "rust/bin/recording/lib/libx264.so.164")
  res = run_stage(sdk, repo, store)
  assert res.returncode != 0 and "Refusing unverified" in res.stderr

  # (b) Toolchain cache candidate is staged cleanly into an isolated temp dir.
  sdk2, repo2, store2 = tmp_path / "b_sdk", tmp_path / "b_repo", tmp_path / "b_store"
  tc_cache = store2 / "gcc-test"
  (tc_cache / "x264/usr/lib/aarch64-linux-gnu").mkdir(parents=True)
  (tc_cache / "x264/usr/lib/aarch64-linux-gnu/libx264.so.164").write_bytes(good_bytes)
  res = run_stage(sdk2, repo2, store2, extra_env={"SSIKSSIK_TOOLCHAIN_CACHE": str(tc_cache)})
  assert res.returncode == 0
  stage_b = Path(res.stdout)
  assert [p.name for p in stage_b.iterdir()] == ["libx264.so.164"]
  assert (stage_b / "libx264.so.164").read_bytes() == good_bytes
  shutil.rmtree(stage_b)

  # (c) Skips corrupt recording copy and symlinked webcam copy, stages ONLY libx264 from webrtc.
  sdk3, repo3, store3 = tmp_path / "c_sdk", tmp_path / "c_repo", tmp_path / "c_store"
  store3.mkdir()
  for name in ("recording", "webcam", "webrtc"):
    (repo3 / "rust/bin" / name / "lib").mkdir(parents=True)
  (repo3 / "rust/bin/recording/lib/libx264.so.164").write_bytes(b"corrupt")
  (repo3 / "rust/bin/webrtc/lib/libx264.so.164").write_bytes(good_bytes)
  (repo3 / "rust/bin/webrtc/lib/libavcodec.so.60").write_bytes(b"sibling-must-not-stage")
  (repo3 / "rust/bin/webcam/lib/libx264.so.164").symlink_to(repo3 / "rust/bin/webrtc/lib/libx264.so.164")
  res = run_stage(sdk3, repo3, store3)
  assert res.returncode == 0
  assert "Ignoring unverified" in res.stderr and "Ignoring symlinked" in res.stderr
  stage_c = Path(res.stdout)
  assert [p.name for p in stage_c.iterdir()] == ["libx264.so.164"]
  assert (stage_c / "libx264.so.164").read_bytes() == good_bytes
  shutil.rmtree(stage_c)

  # Missing verified libx264 fails when required=1 and succeeds when required=0.
  sdk4, repo4, store4 = tmp_path / "d_sdk", tmp_path / "d_repo", tmp_path / "d_store"
  store4.mkdir()
  assert run_stage(sdk4, repo4, store4, required=1).returncode != 0
  res = run_stage(sdk4, repo4, store4, required=0)
  assert res.returncode == 0 and res.stdout == ""


def test_build_sh_offline_wires_verified_x264_rpath_link_and_rejects_corrupt(tmp_path):
  real_root = Path(__file__).resolve().parents[2]
  repo = tmp_path / "repo"
  for rel in (
    "rust/tools/ssikssik_build.sh",
    "rust/tools/ssikssik_toolchain.sh",
    "rust/ci/runtime/build-args.json",
    "rust/ci/runtime/ssikssik-gcc.sha256",
    "openpilot/system/manager/rust_offline.py",
  ):
    dst = repo / rel
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(real_root / rel, dst)
  for pkg in ("openpilot", "openpilot/system", "openpilot/system/manager"):
    (repo / pkg / "__init__.py").touch()

  store = tmp_path / "store"
  sdk = store / "sdk"
  cargo_bin = sdk / "rust/bin/cargo"
  cargo_bin.parent.mkdir(parents=True)
  cargo_log = tmp_path / "cargo_env.json"
  cargo_bin.write_text("\n".join([
    f"#!{sys.executable}",
    "import json, os, pathlib, sys",
    "dest = pathlib.Path(os.environ['CARGO_TARGET_DIR']) / 'aarch64-unknown-linux-gnu/release'",
    "dest.mkdir(parents=True, exist_ok=True)",
    "bins = [sys.argv[i + 1] for i, a in enumerate(sys.argv[:-1]) if a == '--bin']",
    "for b in bins:",
    "  p = dest / b",
    "  p.write_bytes(b'elf')",
    "  p.chmod(0o755)",
    "x264_dirs = [d for d in os.environ.get('LD_LIBRARY_PATH', '').split(':') if '.x264.' in d]",
    "staged = {d: sorted(p.name for p in pathlib.Path(d).iterdir()) for d in x264_dirs if pathlib.Path(d).is_dir()}",
    f"pathlib.Path({str(cargo_log)!r}).write_text(json.dumps({{",
    "  'rustflags': os.environ.get('RUSTFLAGS', ''),",
    "  'ld_library_path': os.environ.get('LD_LIBRARY_PATH', ''),",
    "  'x264_dirs': x264_dirs,",
    "  'staged': staged,",
    "}))",
  ]) + "\n")
  cargo_bin.chmod(0o755)
  gcc_key = hashlib.sha256((repo / "rust/ci/runtime/ssikssik-gcc.sha256").read_bytes()).hexdigest()
  (store / f"gcc-{gcc_key}/gcc").mkdir(parents=True)
  (store / f"gcc-{gcc_key}/llvm").mkdir(parents=True)

  fake_bin = tmp_path / "fake-bin"
  fake_bin.mkdir()
  (fake_bin / "uname").write_text("#!/usr/bin/env bash\necho 'Linux aarch64'\n")
  (fake_bin / "uname").chmod(0o755)
  (fake_bin / "python3").symlink_to(sys.executable)

  def run_build(bins_str, *, out_name, extra_path=None):
    out_dir = tmp_path / out_name
    out_dir.mkdir(exist_ok=True)
    cargo_log.unlink(missing_ok=True)
    path_parts = ([str(extra_path)] if extra_path else []) + [str(fake_bin), os.environ["PATH"]]
    env = dict(
      os.environ,
      PATH=":".join(path_parts),
      OPENPILOT_BUILD_STORE=str(store),
      CARGO_TARGET_DIR=str(tmp_path / "target"),
      SSIKSSIK_UPDATE_OUT=str(out_dir),
      SSIKSSIK_UPDATE_BINS=bins_str,
      SSIKSSIK_SYSTEM_X264=str(tmp_path / "no-system-x264"),
    )
    return out_dir, subprocess.run(
      ["bash", str(repo / "rust/tools/ssikssik_build.sh"), "offline"],
      cwd=repo, env=env, capture_output=True, text=True,
    )

  # 1. Corrupt on-device libx264 is rejected before cargo runs for FFmpeg binaries (real sha256sum).
  rec_lib = repo / "rust/bin/recording/lib"
  rec_lib.mkdir(parents=True)
  (rec_lib / "libx264.so.164").write_bytes(b"corrupt-libx264")
  _, res = run_build("openpilot-webcam", out_name="out_corrupt")
  assert res.returncode == 1
  assert "Missing SHA-256-verified libx264.so.164" in res.stderr
  assert not cargo_log.exists()

  # 2. Non-FFmpeg offline binary succeeds even when no verified libx264 exists, without adding unverified dir.
  out_navi, res = run_build("openpilot-ssikssik-navi", out_name="out_navi")
  assert res.returncode == 0, res.stderr
  assert (out_navi / "openpilot-ssikssik-navi").is_file()
  info = json.loads(cargo_log.read_text())
  assert str(rec_lib) not in info["rustflags"]
  assert str(rec_lib) not in info["ld_library_path"]
  assert info["x264_dirs"] == []

  # 3. Verified on-device libx264 stages ONLY libx264.so.164 into a temp dir, wires both
  #    -Wl,-rpath-link and LD_LIBRARY_PATH, cleans up on exit, and still fails on 1-byte tampering.
  good_bytes = b"\x7fELF-fake-x264-payload"
  good_real_sha = hashlib.sha256(good_bytes).hexdigest()
  expected_pin = runtime.X264_FILES["lib/libx264.so.164"][1]
  real_sha256sum = shutil.which("sha256sum")
  assert real_sha256sum is not None
  shim_bin = tmp_path / "shim-bin"
  shim_bin.mkdir()
  (shim_bin / "sha256sum").write_text("\n".join([
    "#!/usr/bin/env bash",
    f'out=$("{real_sha256sum}" "$@") || exit $?',
    f'printf "%s\\n" "${{out//{good_real_sha}/{expected_pin}}}"',
  ]) + "\n")
  (shim_bin / "sha256sum").chmod(0o755)

  webcam_lib = repo / "rust/bin/webcam/lib"
  webcam_lib.mkdir(parents=True)
  (webcam_lib / "libx264.so.164").write_bytes(good_bytes)
  (webcam_lib / "evil.so").write_bytes(b"must-not-be-exposed")

  out_webcam, res = run_build("openpilot-webcam", out_name="out_webcam", extra_path=shim_bin)
  assert res.returncode == 0, res.stderr
  assert (out_webcam / "openpilot-webcam").is_file()
  info = json.loads(cargo_log.read_text())
  assert len(info["x264_dirs"]) == 1
  stage_dir = info["x264_dirs"][0]
  assert f"-C link-arg=-Wl,-rpath-link,{stage_dir}" in info["rustflags"]
  assert stage_dir in info["ld_library_path"].split(":")
  assert info["staged"][stage_dir] == ["libx264.so.164"]
  assert str(webcam_lib) not in info["rustflags"]
  assert str(webcam_lib) not in info["ld_library_path"]
  assert not Path(stage_dir).exists()

  # Tampering with 1 byte breaks real sha256sum match and aborts before cargo runs.
  (webcam_lib / "libx264.so.164").write_bytes(good_bytes + b"!")
  _, res = run_build("openpilot-webcam", out_name="out_tampered", extra_path=shim_bin)
  assert res.returncode == 1
  assert "Missing SHA-256-verified libx264.so.164" in res.stderr
  assert not cargo_log.exists()


def _make_prebuilt_tar_zst(path: Path, entries: list[tuple[str, bytes, int]]) -> str:
  """Create a .tar.zst archive with arbitrary tarfile entries (name, data, tar_type)."""
  import io
  import tarfile
  import zstandard

  cctx = zstandard.ZstdCompressor(level=3, threads=1)
  with path.open("wb") as raw_f, cctx.stream_writer(raw_f, closefd=False) as zout:
    with tarfile.open(fileobj=zout, mode="w|") as tf:
      for name, data, tar_type in entries:
        info = tarfile.TarInfo(name=name)
        info.type = tar_type
        info.mode = 0o755
        if tar_type in (tarfile.SYMTYPE, tarfile.LNKTYPE):
          info.linkname = data.decode("ascii")
          info.size = 0
          tf.addfile(info)
        else:
          info.size = len(data)
          tf.addfile(info, io.BytesIO(data))
  return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture
def estimators_checkout(tmp_path, monkeypatch):
  """Git checkout with estimators bundle installed and fake prebuilt archive ready."""
  import tarfile

  monkeypatch.chdir(tmp_path)
  monkeypatch.setenv("SSIKSSIK_RUST", "estimators")
  monkeypatch.delenv("SSIKSSIK_RUST_UPDATE_SOURCE", raising=False)
  monkeypatch.delenv("SSIKSSIK_RUST_PREBUILT_FILE", raising=False)
  monkeypatch.setattr(update.rt, "c4_variant", lambda: "20.8-ssikssik-bt2")
  monkeypatch.setattr(update.rt.platform, "system", lambda: "Linux")
  monkeypatch.setattr(update.rt.platform, "machine", lambda: "aarch64")
  original_rb = update.rt.runtime_binaries
  monkeypatch.setattr(update.rt, "runtime_binaries", lambda root=tmp_path: original_rb(root))
  monkeypatch.setattr(update.shutil, "disk_usage", lambda _: SimpleNamespace(free=2 * 1024**3))

  git("init", "-q", "-b", "local")
  est_dir = update.BIN / "estimators"
  est_dir.mkdir(parents=True)
  update.CACHE.mkdir()
  Path("rust/.gitignore").write_text("/bin/\n/.pull/\n")
  elf = b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00"

  est_bins = [*sorted((update.rt.SERVICES | update.rt.ESTIMATORS).values()), update.rt.CHILD]
  outputs = []
  sources = {}
  for binary in est_bins:
    p = est_dir / binary
    p.write_bytes(elf + b"old-" + binary.encode())
    p.chmod(0o755)
    outputs.append(p)
    folder = Path("rust/crates") / binary
    folder.mkdir(parents=True)
    (folder / "Cargo.toml").write_text(f'[package]\nname="{binary}"\n')
    src = folder / "main.rs"
    src.write_text("v1")
    sources[binary] = src
  for name in update.rt.SCHEMAS:
    p = Path(name)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text("schema-v1")
  git("add", "--", "rust/.gitignore", "rust/crates", *update.rt.SCHEMAS)

  ordered_manifest_paths = [
    *[est_dir / b for b in (update.rt.SERVICES | update.rt.ESTIMATORS).values()],
    est_dir / update.rt.CHILD,
    *map(Path, update.rt.SCHEMAS),
  ]
  (est_dir / update.MANIFEST).write_text("".join(f"{update.digest(p)}  {p}\n" for p in ordered_manifest_paths))
  base_head = commit()
  update.write(update.CACHE / "last.json", {"head": base_head, "receipts": update.receipts(update.installed("estimators"))})

  # Commit v2 changing two estimators crates, and build a prebuilt archive at v2.
  sources["openpilot-sensord"].write_text("v2")
  sources["openpilot-logmessaged"].write_text("v2")
  git("add", "--", str(sources["openpilot-sensord"]), str(sources["openpilot-logmessaged"]))
  v2_head = commit()

  prebuilt_path = tmp_path / "upstream-prebuilt.tar.zst"
  archive_sha = _make_prebuilt_tar_zst(
    prebuilt_path,
    [(str(p), elf + b"prebuilt-v2-" + p.name.encode(), tarfile.REGTYPE) for p in outputs],
  )
  schema = update.checkout_schema()
  monkeypatch.setattr(update.rt, "PULL_PREBUILT", {
    schema: (v2_head, "rust-mixed-c4-test", "mixed31-test.tar.zst", archive_sha),
  })
  monkeypatch.setattr(update.rt, "PULL_PREBUILT_BASE_URL", "https://example.invalid/releases/download")

  run = subprocess.run
  monkeypatch.setattr(subprocess, "run", lambda args, **kw: SimpleNamespace(returncode=0, stdout="", stderr="")
                      if args[0] == "ldd" else run(args, **kw))

  def swap(a, b):
    tmp = tmp_path / "exchange"
    a.rename(tmp)
    b.rename(a)
    tmp.rename(b)
  if update.sys.platform != "linux":
    monkeypatch.setattr(update, "exchange", swap)

  return SimpleNamespace(
    tmp_path=tmp_path,
    base_head=base_head,
    v2_head=v2_head,
    outputs=outputs,
    sources=sources,
    prebuilt_path=prebuilt_path,
    archive_sha=archive_sha,
    elf=elf,
  )


def test_prebuilt_prepare_download_cache_and_activate(estimators_checkout, monkeypatch):
  ctx = estimators_checkout
  downloads = []

  def fake_download(url, dest):
    downloads.append(url)
    shutil.copy2(ctx.prebuilt_path, dest)

  monkeypatch.setattr(update, "download_prebuilt", fake_download)
  monkeypatch.setattr(update, "build", Mock(side_effect=AssertionError("local build must not run")))

  sensord = update.BIN / "estimators/openpilot-sensord"
  lagd = update.BIN / "estimators/openpilot-lagd"
  old_sensord_ino = sensord.stat().st_ino
  old_lagd_ino = lagd.stat().st_ino

  # Works with only 2 GiB free (prebuilt-only requires 1 GiB, not 6 GiB).
  update.prepare(ctx.v2_head, "estimators")
  assert len(downloads) == 1
  assert downloads[0] == "https://example.invalid/releases/download/rust-mixed-c4-test/mixed31-test.tar.zst"
  assert sensord.read_bytes().startswith(ctx.elf + b"old-")
  assert sensord.stat().st_ino == old_sensord_ino
  cached = update.CACHE / "prebuilt" / f"{ctx.archive_sha}.tar.zst"
  assert cached.is_file()

  # Second prepare after discarding pending reuses cached archive with zero extra downloads.
  shutil.rmtree(update.CACHE / "pending")
  update.prepare(ctx.v2_head, "estimators")
  assert len(downloads) == 1

  # Activation swaps atomically, keeps unchanged binary inode, and cleans prebuilt cache.
  update.activate("estimators")
  assert sensord.read_bytes() == ctx.elf + b"prebuilt-v2-openpilot-sensord"
  assert lagd.stat().st_ino == old_lagd_ino
  assert not (update.CACHE / "prebuilt").exists()


def test_prebuilt_stale_target_falls_back_to_local_build(estimators_checkout, monkeypatch):
  ctx = estimators_checkout
  # Commit v3 modifying only openpilot-sensord after v2_head (source_head of prebuilt).
  ctx.sources["openpilot-sensord"].write_text("v3")
  git("add", "--", str(ctx.sources["openpilot-sensord"]))
  v3_head = commit()

  monkeypatch.setattr(update, "download_prebuilt", lambda _url, dest: shutil.copy2(ctx.prebuilt_path, dest))
  # Local build needs >= 6 GiB free.
  monkeypatch.setattr(update.shutil, "disk_usage", lambda _: SimpleNamespace(free=2 * 1024**3))
  with pytest.raises(update.TransientUpdateError, match="less than 6 GiB"):
    update.prepare(v3_head, "estimators")

  monkeypatch.setattr(update.shutil, "disk_usage", lambda _: SimpleNamespace(free=10 * 1024**3))
  built_targets = []

  def fake_build(targets, stage):
    built_targets.extend(sorted(targets))
    for p in targets:
      dst = stage / p
      dst.unlink()
      dst.write_bytes(ctx.elf + b"local-v3-" + p.name.encode())
      dst.chmod(0o755)

  monkeypatch.setattr(update, "build", fake_build)
  # Strict prebuilt-only mode refuses stale targets deterministically.
  monkeypatch.setenv("SSIKSSIK_RUST_UPDATE_SOURCE", "prebuilt")
  with pytest.raises(update.DeterministicUpdateError, match="openpilot-sensord"):
    update.prepare(v3_head, "estimators")

  # Default auto mode takes logmessaged from prebuilt and builds only sensord locally.
  monkeypatch.setenv("SSIKSSIK_RUST_UPDATE_SOURCE", "auto")
  update.prepare(v3_head, "estimators")
  assert built_targets == [update.BIN / "estimators/openpilot-sensord"]
  update.activate("estimators")
  assert (update.BIN / "estimators/openpilot-logmessaged").read_bytes() == ctx.elf + b"prebuilt-v2-openpilot-logmessaged"
  assert (update.BIN / "estimators/openpilot-sensord").read_bytes() == ctx.elf + b"local-v3-openpilot-sensord"


def test_prebuilt_local_override_mode_and_file(estimators_checkout, monkeypatch):
  ctx = estimators_checkout
  # Local file override works offline without invoking download_prebuilt or build.
  monkeypatch.setenv("SSIKSSIK_RUST_PREBUILT_FILE", str(ctx.prebuilt_path))
  monkeypatch.setattr(update, "download_prebuilt", Mock(side_effect=AssertionError("network must not run")))
  monkeypatch.setattr(update, "build", Mock(side_effect=AssertionError("local build must not run")))
  update.prepare(ctx.v2_head, "estimators")
  assert (update.CACHE / "pending/ready.json").is_file()
  shutil.rmtree(update.CACHE / "pending")

  # 1-byte tampered local override fails deterministically.
  bad = ctx.tmp_path / "tampered.tar.zst"
  bad.write_bytes(ctx.prebuilt_path.read_bytes() + b"x")
  monkeypatch.setenv("SSIKSSIK_RUST_PREBUILT_FILE", str(bad))
  with pytest.raises(update.DeterministicUpdateError, match="digest mismatch"):
    update.prepare(ctx.v2_head, "estimators")

  # SSIKSSIK_RUST_UPDATE_SOURCE=local bypasses prebuilt completely.
  monkeypatch.delenv("SSIKSSIK_RUST_PREBUILT_FILE", raising=False)
  monkeypatch.setenv("SSIKSSIK_RUST_UPDATE_SOURCE", "local")
  monkeypatch.setattr(update.shutil, "disk_usage", lambda _: SimpleNamespace(free=10 * 1024**3))
  local_called = []

  def fake_build(targets, stage):
    local_called.extend(sorted(targets))
    for p in targets:
      dst = stage / p
      dst.unlink()
      dst.write_bytes(ctx.elf + b"local-" + p.name.encode())
      dst.chmod(0o755)

  monkeypatch.setattr(update, "build", fake_build)
  update.prepare(ctx.v2_head, "estimators")
  assert len(local_called) == 2


def test_prebuilt_download_error_and_corrupt_hash_are_transient(estimators_checkout, monkeypatch):
  ctx = estimators_checkout
  monkeypatch.setattr(update, "build", Mock(side_effect=AssertionError("must not fall back when pinned prebuilt fails transiently")))

  # Network failure -> TransientUpdateError (exit 69), no leftover .part files.
  monkeypatch.setattr(update, "download_prebuilt", Mock(side_effect=update.TransientUpdateError("offline")))
  with pytest.raises(update.TransientUpdateError, match="offline"):
    update.prepare(ctx.v2_head, "estimators")
  assert not list((update.CACHE / "prebuilt").glob("*.part*"))

  # Corrupt downloaded payload -> TransientUpdateError (protects against captive portal), deletes bad file.
  def bad_download(_url, dest):
    dest.write_bytes(b"captive-portal-html")

  monkeypatch.setattr(update, "download_prebuilt", bad_download)
  with pytest.raises(update.TransientUpdateError, match="digest mismatch"):
    update.prepare(ctx.v2_head, "estimators")
  assert not list((update.CACHE / "prebuilt").glob("*"))


@pytest.mark.parametrize(("case", "entries", "match"), [
  ("traversal", [("../rust/bin/estimators/openpilot-sensord", b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00x", 0)], "traversal"),
  ("absolute", [("/rust/bin/estimators/openpilot-sensord", b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00x", 0)], "unsafe path"),
  ("symlink", [("rust/bin/estimators/openpilot-sensord", b"/bin/sh", 2)], "refusing link"),
  ("non_elf", [("rust/bin/estimators/openpilot-sensord", b"#!/bin/sh\necho nope\n", 0)], "ELF64 AArch64"),
  ("wrong_arch", [("rust/bin/estimators/openpilot-sensord", b"\x7fELF\x02\x01" + bytes(12) + b"\x3e\x00x", 0)], "ELF64 AArch64"),
  ("missing", [("rust/bin/estimators/openpilot-logmessaged", b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00x", 0)], "missing binaries"),
  ("duplicate", [
    ("rust/bin/estimators/openpilot-sensord", b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00a", 0),
    ("rust/bin/estimators/openpilot-sensord", b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00b", 0),
  ], "duplicate binary"),
])
def test_prebuilt_extraction_security(tmp_path, case, entries, match):
  import tarfile

  type_map = {0: tarfile.REGTYPE, 2: tarfile.SYMTYPE}
  archive = tmp_path / f"{case}.tar.zst"
  _make_prebuilt_tar_zst(archive, [(n, d, type_map[t]) for n, d, t in entries])
  stage = tmp_path / "stage"
  (stage / "rust/bin/estimators").mkdir(parents=True)
  target = Path("rust/bin/estimators/openpilot-sensord")
  with pytest.raises(update.DeterministicUpdateError, match=match):
    update.extract_prebuilt(archive, {target}, stage)


def test_prebuilt_pack_deterministic_and_validates(tmp_path):
  from rust.tools import ssikssik_prebuilt_pack as pack

  expected = pack.expected_mixed31_executables()
  assert len(expected) == 31
  stage = tmp_path / "stage"
  elf = b"\x7fELF\x02\x01" + bytes(12) + b"\xb7\x00"
  for rel in expected:
    p = stage / rel
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(elf + rel.encode())
    p.chmod(0o755)

  out1 = tmp_path / "a.tar.zst"
  out2 = tmp_path / "b.tar.zst"
  sha1, size1, d1 = pack.pack_mixed31(stage, out1, verify_pins=False, zstd_level=3)
  sha2, size2, d2 = pack.pack_mixed31(stage, out2, verify_pins=False, zstd_level=3)
  assert sha1 == sha2 and size1 == size2 and len(d1) == 31 and d1 == d2
  assert out1.read_bytes() == out2.read_bytes()
  assert (tmp_path / "a.tar.zst.sha256").read_text() == f"{sha1}  a.tar.zst\n"
