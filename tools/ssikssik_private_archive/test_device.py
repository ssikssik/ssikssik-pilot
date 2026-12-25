import hashlib
import os
import struct
import tempfile
import time
import unittest  # noqa: TID251 - the standalone tool also runs on hosts without pytest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock  # noqa: TID251

if __package__:
  from .device import Device
else:
  from device import Device


ROUTE = "00000442--1234abcdef"
SEGMENT = ROUTE + "--2"
DENIED = (ValueError, OSError)


class Fixture:
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.base = Path(tmp.name).resolve()
    self.data, self.proc, self.shm = self.base / "data", self.base / "proc", self.base / "shm"
    self.shm.mkdir()
    self.flags = self.data / "params/d"
    self.flags.mkdir(parents=True)
    self.flag("IsOnroad", "0")
    self.flag("IsOffroad", "1")
    self.boot = self.proc / "sys/kernel/random/boot_id"
    self.boot.parent.mkdir(parents=True)
    self.boot.write_text("test-boot")
    (self.proc / "cmdline").write_text("foo=1 androidboot.serialno=test-only debug")
    (self.proc / "uptime").write_text("180.5 50.0\n")
    self.fds = self.proc / "1234/fd"
    self.fds.mkdir(parents=True)
    self.device = Device(self.data, self.proc, self.shm)
    self.owner = hashlib.sha256(b"test-only").hexdigest()
    self.session = self.device.session(self.owner)
    self.args = self.owner, self.session, SEGMENT
    self.root = self.data / "media/0/realdata"
    self.segment = self.make_segment(SEGMENT)
    self.snapshot = self.device.snapshot(*self.args)
    self.digests = {k: hashlib.sha256((self.segment / k).read_bytes()).hexdigest() for k in self.snapshot}

  def flag(self, name, value, age=120):
    flag = self.flags / name
    flag.write_text(value)
    self.age(flag, age)

  @staticmethod
  def age(path, age=120):
    timestamp = time.time_ns() - age * 1_000_000_000
    os.utime(path, ns=(timestamp, timestamp))

  def make_segment(self, name):
    path = self.root / name
    path.mkdir(parents=True)
    for filename, content in (("rlog.zst", b"r" * 300000), ("qlog.zst", b"quick"), ("qcamera.ts", b"cam")):
      (path / filename).write_bytes(content)
      self.age(path / filename)
    return path

  def remove(self):
    self.device.remove(*self.args, self.snapshot, self.digests)


class DeviceTest(Fixture, unittest.TestCase):
  def test_session_requires_timestamp_and_device(self):
    self.assertEqual(self.device.identity(), self.owner)
    with self.assertRaises(ValueError):
      self.device.session("a" * 64)
    (self.proc / "uptime").write_text("89 0")
    with self.assertRaises(ValueError):
      self.device.session(self.owner)
    (self.proc / "uptime").write_text("100 0")
    with self.assertRaises(ValueError):
      self.device.session(self.owner)
    (self.proc / "uptime").write_text("180 0")
    for name, wanted in (("IsOnroad", "0"), ("IsOffroad", "1")):
      for value, age in ((wanted, 59), (wanted, 200), ("", 125), ("1" if wanted == "0" else "0", 125), (wanted + "\n", 125)):
        self.flag(name, value, age)
        with self.assertRaises(ValueError):
          self.device.session(self.owner)
      self.flag(name, wanted)
    for line in ("foo=1", "androidboot.serialno=", "androidboot.serialno=unknown", "androidboot.serialno=x androidboot.serialno=y"):
      (self.proc / "cmdline").write_text(line)
      with self.assertRaises(ValueError):
        self.device.identity()

  def test_reboot_invalidates_old_verification(self):
    self.boot.write_text("another-boot")
    with self.assertRaises(ValueError):
      self.remove()
    self.assertEqual(set(self.snapshot), set(os.listdir(self.segment)))

  def test_new_offroad_session_invalidates_old_verification(self):
    self.flag("IsOnroad", "1")
    self.flag("IsOnroad", "0")
    self.assertNotEqual(self.device.session(self.owner), self.session)
    with self.assertRaises(ValueError):
      self.remove()
    self.assertEqual(set(self.snapshot), set(os.listdir(self.segment)))

  def test_listing_orders_numerically_and_ignores_incomplete_or_unrelated_paths(self):
    older = "0000003a--01234abcde--99"
    self.make_segment(older)
    self.make_segment(ROUTE + "--10")
    for name in ("boot", "crash", "other", SEGMENT + "--0", ROUTE + "--01"):
      self.make_segment(name)
    self.make_segment(ROUTE + "--1").joinpath("rlog.lock").touch()
    self.make_segment(ROUTE + "--3").joinpath("qlog.zst").unlink()
    self.make_segment(ROUTE + "--4").joinpath("fcamera.hevc").touch()
    self.make_segment(ROUTE + "--5").joinpath("unexpected").touch()
    self.make_segment(ROUTE + "--6").joinpath("qcamera.ts").write_bytes(b"recent")
    (self.root / (ROUTE + "--8")).symlink_to(self.segment)
    self.assertEqual(self.device.listing(self.owner, self.session), [older, SEGMENT, ROUTE + "--10"])
    for path in ("../" + SEGMENT, str(self.segment), ROUTE + "--8", "boot", "unknown"):
      with self.assertRaises(DENIED):
        self.device.snapshot(self.owner, self.session, path)

  def test_locked_and_new_files_never_removed(self):
    for name in ("rlog.lock", "qcamera.ts.lock", "fcamera.hevc", "unrelated"):
      target = self.segment / name
      target.write_bytes(b"new")
      self.age(target)
      with self.assertRaises(ValueError):
        self.remove()
      self.assertEqual(set(self.snapshot) | {name}, set(os.listdir(self.segment)))
      target.unlink()

  def test_directory_and_file_links_are_not_followed(self):
    outside = self.base / "other"
    self.segment.rename(outside)
    self.segment.symlink_to(outside)
    with self.assertRaises(DENIED):
      self.remove()
    self.segment.unlink()
    outside.rename(self.segment)
    item = self.segment / "rlog.zst"
    item.rename(outside)
    item.symlink_to(outside)
    with self.assertRaises(DENIED):
      self.device.snapshot(*self.args)
    item.unlink()
    os.link(outside, item)
    with self.assertRaises(DENIED):
      self.device.snapshot(*self.args)
    self.assertTrue(outside.exists())

  def test_open_file_is_busy_but_open_directory_is_not(self):
    (self.fds / "3").symlink_to(self.segment)
    self.assertEqual(self.device.snapshot(*self.args), self.snapshot)
    (self.fds / "4").symlink_to(self.segment / "rlog.zst")
    self.assertEqual(self.device.listing(self.owner, self.session), [])
    with self.assertRaises(ValueError):
      self.remove()
    self.assertEqual(set(self.snapshot), set(os.listdir(self.segment)))

  def test_hashes_and_successful_verified_removal(self):
    untouched = self.make_segment(ROUTE + "--99")
    self.assertEqual(self.device.hashes(*self.args, self.snapshot), self.digests)
    self.remove()
    self.assertFalse(self.segment.exists())
    self.assertTrue(untouched.exists())

  def test_guarded_stream(self):
    self.assertEqual(b"".join(self.device.chunks(*self.args, self.snapshot, "rlog.zst")), b"r" * 300000)
    with self.assertRaises(ValueError):
      next(self.device.chunks(*self.args, self.snapshot, "../rlog.zst"))

  def test_restart_or_edit_during_stream_rejects_result(self):
    for mode in ("restart", "open", "lock"):
      blocks = self.device.chunks(*self.args, self.snapshot, "rlog.zst")
      next(blocks)
      if mode == "restart":
        self.flag("IsOnroad", "1")
      elif mode == "open":
        (self.fds / "5").symlink_to(self.segment / "rlog.zst")
      else:
        (self.segment / "rlog.lock").touch()
      with self.assertRaises(ValueError):
        list(blocks)
        self.device.hashes(*self.args, self.snapshot)
      self.assertEqual(self.segment.joinpath("qlog.zst").read_bytes(), b"quick")
      (self.fds / "5").unlink(missing_ok=True)
      (self.segment / "rlog.lock").unlink(missing_ok=True)
      self.flag("IsOnroad", "0")
      self.args = self.owner, self.device.session(self.owner), SEGMENT

  def test_missing_or_incomplete_verification_never_deletes(self):
    for bad in ({}, {"qlog.zst": self.digests["qlog.zst"]}, {**self.digests, "rlog.zst": "0" * 64}, {**self.digests, "extra": "bad"}):
      with self.assertRaises(ValueError):
        self.device.remove(*self.args, self.snapshot, bad)
      self.assertEqual(set(self.snapshot), set(os.listdir(self.segment)))

  def test_same_size_and_mtime_do_not_replace_a_digest_check(self):
    path = self.segment / "qlog.zst"
    original = path.stat()
    path.write_bytes(b"wrong")
    os.utime(path, ns=(original.st_atime_ns, original.st_mtime_ns))
    self.assertEqual(self.device.snapshot(*self.args), self.snapshot)
    with self.assertRaisesRegex(ValueError, "digest mismatch"):
      self.remove()
    self.assertEqual(set(self.snapshot), set(os.listdir(self.segment)))

  def test_busy_skips_restricted_helpers_but_fails_closed_on_normal_process(self):
    (self.proc / "self").mkdir(exist_ok=True)
    (self.proc / "self/status").write_text("CapPrm:\t0000000000000000\n")
    helper = self.proc / "2222"
    (helper / "fd").mkdir(parents=True)
    (helper / "fd/0").symlink_to(self.base / "helper-fd")
    (helper / "status").write_text("CapPrm:\t0000000800000000\n")

    real_readlink = os.readlink

    def guarded_readlink(path):
      if Path(path) == helper / "fd/0":
        raise PermissionError(13, "Permission denied", str(path))
      return real_readlink(path)

    with mock.patch("os.readlink", side_effect=guarded_readlink):
      self.assertEqual(self.device.listing(self.owner, self.session), [SEGMENT])
      # Readable openpilot processes are still inspected even when a helper is skipped.
      (self.fds / "4").symlink_to(self.segment / "rlog.zst")
      self.assertEqual(self.device.listing(self.owner, self.session), [])
      (self.fds / "4").unlink()
      # Ordinary same-UID processes without extra capabilities still fail closed.
      (helper / "status").write_text("CapPrm:\t0000000000000000\n")
      with self.assertRaises(PermissionError):
        self.device.listing(self.owner, self.session)
      (helper / "status").unlink()
      with self.assertRaises(PermissionError):
        self.device.listing(self.owner, self.session)

    # Non-dumpable same-UID helpers (e.g. sshd, sd-pam, sftp-server) expose /proc/<pid>/fd owned by root.
    real_iterdir = Path.iterdir
    real_lstat = Path.lstat

    def guarded_iterdir(path):
      if path == helper / "fd":
        raise PermissionError(13, "Permission denied", str(path))
      return real_iterdir(path)

    def non_dumpable_lstat(path):
      if path == helper / "fd":
        return SimpleNamespace(st_uid=os.geteuid() + 1)
      return real_lstat(path)

    with mock.patch.object(Path, "iterdir", autospec=True, side_effect=guarded_iterdir):
      with mock.patch.object(Path, "lstat", autospec=True, side_effect=non_dumpable_lstat):
        self.assertEqual(self.device.listing(self.owner, self.session), [SEGMENT])
      with self.assertRaises(PermissionError):
        self.device.listing(self.owner, self.session)

  def test_stale_lock_rules_accept_only_previous_boot_old_empty_regular_unheld_locks(self):
    # Fresh 0-byte lock: rejected.
    seg_fresh = self.make_segment(ROUTE + "--20")
    (seg_fresh / "rlog.lock").touch()
    self.assertNotIn(seg_fresh.name, self.device.listing(self.owner, self.session))

    # Old (>1h) 0-byte lock from previous boot (>uptime): accepted, excluded from snapshot, and cleaned.
    seg_stale = self.make_segment(ROUTE + "--21")
    for lock_name in ("rlog.lock", "qcamera.ts.lock"):
      lock = seg_stale / lock_name
      lock.touch()
      self.age(lock, age=7200)
    self.assertIn(seg_stale.name, self.device.listing(self.owner, self.session))
    args = self.owner, self.session, seg_stale.name
    snap = self.device.snapshot(*args)
    self.assertEqual(set(snap), {"rlog.zst", "qlog.zst", "qcamera.ts"})
    digests = self.device.hashes(*args, snap)

    # Busy fd under segment with stale lock: rejected at listing, snapshot, and remove.
    (self.fds / "9").symlink_to(seg_stale / "rlog.zst")
    self.assertNotIn(seg_stale.name, self.device.listing(self.owner, self.session))
    with self.assertRaises(ValueError):
      self.device.snapshot(*args)
    with self.assertRaises(ValueError):
      self.device.remove(*args, snap, digests)
    self.assertTrue((seg_stale / "rlog.lock").exists())
    (self.fds / "9").unlink()

    # Verified remove unlinks stale locks and removes the segment cleanly.
    self.device.remove(*args, snap, digests)
    self.assertFalse(seg_stale.exists())

    # Old (>1h) 0-byte lock created during the current boot (age <= uptime): rejected.
    seg_cur_boot = self.make_segment(ROUTE + "--22")
    cur_lock = seg_cur_boot / "rlog.lock"
    cur_lock.touch()
    self.age(cur_lock, age=7200)
    (self.proc / "uptime").write_text("10800.0 50.0\n")
    self.assertNotIn(seg_cur_boot.name, self.device.listing(self.owner, self.session))
    with self.assertRaises(ValueError):
      self.device.snapshot(self.owner, self.session, seg_cur_boot.name)
    (self.proc / "uptime").write_text("180.5 50.0\n")

    # Non-zero old lock: rejected.
    seg_nonzero = self.make_segment(ROUTE + "--23")
    nz_lock = seg_nonzero / "rlog.lock"
    nz_lock.write_bytes(b"1")
    self.age(nz_lock, age=7200)
    self.assertNotIn(seg_nonzero.name, self.device.listing(self.owner, self.session))
    with self.assertRaises(ValueError):
      self.device.snapshot(self.owner, self.session, seg_nonzero.name)

    # Symlink old lock: rejected.
    seg_symlink = self.make_segment(ROUTE + "--24")
    target = self.base / "empty-target"
    target.touch()
    self.age(target, age=7200)
    (seg_symlink / "qcamera.ts.lock").symlink_to(target)
    self.assertNotIn(seg_symlink.name, self.device.listing(self.owner, self.session))
    with self.assertRaises(ValueError):
      self.device.snapshot(self.owner, self.session, seg_symlink.name)
    self.assertTrue(target.exists())

    # Hardlinked old lock: rejected.
    seg_hardlink = self.make_segment(ROUTE + "--25")
    os.link(target, seg_hardlink / "rlog.lock")
    self.assertNotIn(seg_hardlink.name, self.device.listing(self.owner, self.session))
    with self.assertRaises(ValueError):
      self.device.snapshot(self.owner, self.session, seg_hardlink.name)

    # Unknown .lock filename: rejected even if old and 0-byte.
    seg_unknown = self.make_segment(ROUTE + "--26")
    unknown_lock = seg_unknown / "unexpected.lock"
    unknown_lock.touch()
    self.age(unknown_lock, age=7200)
    self.assertNotIn(seg_unknown.name, self.device.listing(self.owner, self.session))
    with self.assertRaises(ValueError):
      self.device.snapshot(self.owner, self.session, seg_unknown.name)

  def test_remove_refuses_lock_replaced_with_fresh_or_nonzero_after_snapshot(self):
    lock = self.segment / "rlog.lock"
    lock.touch()
    self.age(lock, age=7200)
    snap = self.device.snapshot(*self.args)
    digests = self.device.hashes(*self.args, snap)

    # Replaced with a fresh 0-byte lock before remove: refused, nothing deleted.
    self.age(lock, age=5)
    with self.assertRaises(ValueError):
      self.device.remove(*self.args, snap, digests)
    self.assertEqual(set(snap) | {"rlog.lock"}, set(os.listdir(self.segment)))

    # Replaced with non-zero lock before remove: refused, nothing deleted.
    lock.write_bytes(b"x")
    self.age(lock, age=7200)
    with self.assertRaises(ValueError):
      self.device.remove(*self.args, snap, digests)
    self.assertEqual(set(snap) | {"rlog.lock"}, set(os.listdir(self.segment)))

  def _activate_manager(self, cmdline=b"/data/openpilot/rust/bin/openpilot-manager\x00--root\x00/data/openpilot\x00",
                        write_pointer=64, write_uid=1234, status=b"State:\tS (sleeping)\n"):
    (self.shm / "msgq_managerState").write_bytes(struct.pack("<QQQ", 1, write_pointer, write_uid))
    mgr = self.proc / "5678"
    (mgr / "fd").mkdir(parents=True, exist_ok=True)
    (mgr / "cmdline").write_bytes(cmdline)
    (mgr / "status").write_bytes(status)
    return mgr

  def test_monotonic_fallback_recovers_after_forward_and_backward_ntp_clock_jumps(self):
    # Forward +3.5h NTP jump after manager wrote flags at boot (exact comma 4 boot failure).
    dev = Device(self.data, self.proc, self.shm)
    self.flag("IsOnroad", "0", age=12600)
    self.flag("IsOffroad", "1", age=12600)
    self._activate_manager()
    # Early boot poll records first observation once manager is live, still blocks while uptime < 90.
    (self.proc / "uptime").write_text("34.0 10.0\n")
    with self.assertRaisesRegex(ValueError, "device starting"):
      dev.session(self.owner)
    # At uptime=93s only 59s have elapsed monotonically: still blocked.
    (self.proc / "uptime").write_text("93.0 10.0\n")
    with self.assertRaisesRegex(ValueError, "waiting for monotonic offroad stability"):
      dev.session(self.owner)
    # At uptime=94s full 60s monotonic offroad stability with live manager: succeeds.
    (self.proc / "uptime").write_text("94.0 10.0\n")
    tok = dev.session(self.owner)
    self.assertEqual(len(tok), 64)
    # Subsequent checks on the same unchanged flags keep the exact same session token.
    (self.proc / "uptime").write_text("125.0 10.0\n")
    self.assertEqual(dev.session(self.owner), tok)

    # Backward -5m NTP jump (negative wall-clock age) also recovers via pure monotonic stability.
    self.flag("IsOnroad", "0", age=-300)
    self.flag("IsOffroad", "1", age=-300)
    (self.proc / "uptime").write_text("200.0 10.0\n")
    with self.assertRaisesRegex(ValueError, "waiting for monotonic offroad stability"):
      dev.session(self.owner)
    (self.proc / "uptime").write_text("260.0 10.0\n")
    tok2 = dev.session(self.owner)
    self.assertNotEqual(tok2, tok)

    # Python manager argv is also recognized.
    self._activate_manager(cmdline=b"/usr/local/venv/bin/python\x00./manager.py\x00")
    self.assertEqual(dev.session(self.owner), tok2)

    # Going onroad clears monotonic state and requires a fresh 60s wait after returning offroad.
    self.flag("IsOnroad", "1", age=-300)
    with self.assertRaisesRegex(ValueError, "not offroad"):
      dev.session(self.owner)
    self.flag("IsOnroad", "0", age=-300)
    (self.proc / "uptime").write_text("270.0 10.0\n")
    with self.assertRaisesRegex(ValueError, "waiting for monotonic offroad stability"):
      dev.session(self.owner)
    (self.proc / "uptime").write_text("329.0 10.0\n")
    with self.assertRaisesRegex(ValueError, "waiting for monotonic offroad stability"):
      dev.session(self.owner)
    (self.proc / "uptime").write_text("330.0 10.0\n")
    self.assertNotEqual(dev.session(self.owner), tok2)

  def test_monotonic_fallback_fails_closed_without_live_published_manager(self):
    self.flag("IsOnroad", "0", age=12600)
    self.flag("IsOffroad", "1", age=12600)
    for label, setup in (
      ("no_shm_or_proc", lambda: None),
      ("unpublished_shm_zero_ptr", lambda: self._activate_manager(write_pointer=0)),
      ("unpublished_shm_zero_uid", lambda: self._activate_manager(write_uid=0)),
      ("zombie_manager", lambda: self._activate_manager(status=b"State:\tZ (zombie)\n")),
      ("inspect_helper", lambda: self._activate_manager(cmdline=b"/data/openpilot/rust/bin/openpilot-manager\x00--inspect\x00")),
      ("unrelated_process", lambda: self._activate_manager(cmdline=b"/usr/bin/python3\x00worker.py\x00")),
    ):
      with self.subTest(label=label):
        (self.shm / "msgq_managerState").unlink(missing_ok=True)
        mgr = self.proc / "5678"
        if mgr.exists():
          for f in ("cmdline", "status"):
            (mgr / f).unlink(missing_ok=True)
        setup()
        dev = Device(self.data, self.proc, self.shm)
        for up in ("100.0 10.0\n", "200.0 10.0\n", "700.0 10.0\n"):
          (self.proc / "uptime").write_text(up)
          with self.assertRaisesRegex(ValueError, "stale boot state"):
            dev.session(self.owner)

    # Symlink msgq_managerState is rejected (O_NOFOLLOW).
    real_shm = self.base / "fake_shm"
    real_shm.write_bytes(struct.pack("<QQQ", 1, 64, 1234))
    (self.shm / "msgq_managerState").unlink(missing_ok=True)
    (self.shm / "msgq_managerState").symlink_to(real_shm)
    (self.proc / "5678/cmdline").write_bytes(b"/data/openpilot/rust/bin/openpilot-manager\x00--root\x00/data/openpilot\x00")
    (self.proc / "5678/status").write_bytes(b"State:\tS (sleeping)\n")
    dev = Device(self.data, self.proc, self.shm)
    for up in ("100.0 10.0\n", "200.0 10.0\n"):
      (self.proc / "uptime").write_text(up)
      with self.assertRaises(ValueError):
        dev.session(self.owner)

  def test_stale_lock_refuses_pre_ntp_current_boot_lock_after_forward_clock_jump(self):
    # Boot had +4h NTP forward jump: IsOnroad/IsOffroad written at pre-NTP boot floor (age=14400s).
    dev = Device(self.data, self.proc, self.shm)
    self.flag("IsOnroad", "0", age=14400)
    self.flag("IsOffroad", "1", age=14400)
    self._activate_manager()
    (self.proc / "uptime").write_text("120.0 10.0\n")
    with self.assertRaises(ValueError):
      dev.session(self.owner)
    (self.proc / "uptime").write_text("180.0 10.0\n")
    sess = dev.session(self.owner)

    # Lock created during this boot right after flags (pre-NTP, age=14390s > uptime & > 3600s): MUST BE REFUSED.
    seg_pre_ntp = self.make_segment(ROUTE + "--40")
    lock_cur = seg_pre_ntp / "rlog.lock"
    lock_cur.touch()
    self.age(lock_cur, age=14390)
    self.assertNotIn(seg_pre_ntp.name, dev.listing(self.owner, sess))
    self.assertEqual(dev.last_skip_summary.get("current-boot or recent lock file"), 1)

    # Lock created genuinely >1h BEFORE pre-NTP boot floor (age=18600s): safely accepted.
    seg_old = self.make_segment(ROUTE + "--41")
    lock_old = seg_old / "rlog.lock"
    lock_old.touch()
    self.age(lock_old, age=18600)
    self.assertIn(seg_old.name, dev.listing(self.owner, sess))


if __name__ == "__main__":
  unittest.main()
