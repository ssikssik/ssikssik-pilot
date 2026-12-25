import asyncio
import hashlib
import json
import sqlite3
import unittest  # noqa: TID251
from unittest.mock import Mock, patch  # noqa: TID251

import requests
from aiohttp.test_utils import TestServer

from openpilot.selfdrive.ssikssik import web_upload
from tools.ssikssik_upload_server.server import create_app  # noqa: TID251
from tools.ssikssik_upload_server.tests.test_server import config  # noqa: TID251
from . import client, settings
from .test_device import Fixture, ROUTE, SEGMENT
from .worker import OwnerDevice, drain, enable, main, registration_code


def reply(payload, status=200):
  response = requests.Response()
  response.status_code = status
  response._content = json.dumps(payload).encode()
  return response


class WorkerTest(Fixture, unittest.TestCase):
  def setUp(self):
    super().setUp()
    self.device = OwnerDevice(self.data, self.proc, self.shm)
    (self.flags / "DongleId").write_text("0123456789abcdef")
    self.http = Mock()
    self.http.post.return_value = reply({"ok": True, "token": "test", "archiveVersion": 1})

  def test_unenrolled_and_cloned_marker_do_not_contact_server(self):
    with self.assertRaises(FileNotFoundError):
      drain(self.device, self.http)
    self.device.config.mkdir()
    for owner in (b"f" * 64, b"", b"unknown"):
      (self.device.config / "owner.sha256").write_bytes(owner)
      with self.assertRaises(ValueError):
        drain(self.device, self.http)
    self.assertFalse(self.http.mock_calls)
    self.assertTrue(self.segment.exists())

  def test_registration_requires_offroad_and_receipt_support(self):
    self.flag("IsOnroad", "1")
    with self.assertRaises(ValueError):
      enable(self.device, self.http)
    self.http.post.assert_not_called()
    self.flag("IsOnroad", "0")
    self.http.post.return_value = reply({"ok": True, "token": "test"})
    with self.assertRaises(client.ArchiveError):
      enable(self.device, self.http)
    self.assertFalse(self.device.config.exists())

  def test_registration_does_not_send_metadata_or_accept_a_placeholder(self):
    self.assertRegex(registration_code(self.device), r"^[0-9a-f]{64}$")
    (self.flags / "DongleId").write_text("UnregisteredDevice")
    for fn in (lambda: registration_code(self.device), lambda: enable(self.device, self.http)):
      with self.assertRaises(ValueError):
        fn()
    self.assertFalse(self.http.mock_calls)
    self.assertFalse(self.device.config.exists())

  def test_failed_optional_enrollment_never_publishes_a_partial_marker(self):
    with patch("os.fsync", side_effect=OSError()):
      with self.assertRaises(OSError):
        enable(self.device, self.http)
    self.assertFalse(list(self.device.config.iterdir()))
    enable(self.device, self.http)
    enable(self.device, self.http)
    self.assertEqual(self.device.enrolled(), self.owner)

  def test_daily_quota_stops_batch_and_waits_until_next_utc_day(self):
    enable(self.device, self.http)
    second = self.make_segment(ROUTE + "--3")
    response = reply({}, 413)
    response.headers["X-Archive-Quota"] = "daily"
    self.http.put.return_value = response
    with self.assertRaises(client.ArchiveQuota):
      drain(self.device, self.http)
    self.http.put.assert_called_once()
    self.assertTrue(self.segment.exists() and second.exists())
    with (patch("sys.argv", ["worker"]), patch.object(OwnerDevice, "enrolled", return_value=self.owner),
          patch.object(OwnerDevice, "config", self.device.config), patch(__package__ + ".worker.drain", side_effect=client.ArchiveQuota()),
          patch("time.time_ns", return_value=86390 * 1_000_000_000), patch("time.sleep", side_effect=KeyboardInterrupt()) as sleep):
      with self.assertRaises(KeyboardInterrupt):
        main()
      sleep.assert_called_once_with(40)

  def test_no_network_for_driving_active_or_empty(self):
    enable(self.device, self.http)
    self.http.reset_mock()
    self.flag("IsOnroad", "1")
    with self.assertRaises(ValueError):
      drain(self.device, self.http)
    self.flag("IsOnroad", "0")
    (self.segment / "qcamera.ts.lock").touch()
    self.assertEqual(drain(self.device, self.http), 0)
    self.assertFalse(self.http.mock_calls)

  def test_pausing_is_persistent_and_keeps_enrollment_and_manual_uploads(self):
    with patch.object(settings, "OwnerDevice", return_value=self.device):
      self.assertIsNone(self.device.automatic())
      self.assertIsNone(settings.session_tag())
      enable(self.device, self.http)
      self.assertTrue(self.device.automatic())
      self.assertFalse(self.device.set_automatic(False))
      self.assertFalse(OwnerDevice(self.data, self.proc).automatic())
      self.assertEqual(settings.session_tag(), "private-79ea8a91af2613d20cf393dd")
      self.http.reset_mock()
      with self.assertRaises(ValueError):
        drain(self.device, self.http)
      self.assertFalse(self.http.mock_calls)
      self.assertEqual(self.device.enrolled(), self.owner)
      self.assertTrue(self.segment.exists())
      (self.proc / "cmdline").write_text("androidboot.serialno=other")
      self.assertIsNone(self.device.automatic())
      self.assertIsNone(settings.session_tag())
      with self.assertRaises(ValueError):
        self.device.set_automatic(True)
      self.assertEqual((self.device.config / "automatic").read_bytes(), b"0\n")

  def test_quick_pause_invalidates_both_stream_and_pending_removal(self):
    enable(self.device, self.http)
    args = self.owner, self.device.session(self.owner), SEGMENT
    stream = self.device.chunks(*args, self.snapshot, "rlog.zst")
    next(stream)
    self.device.set_automatic(False)
    self.device.set_automatic(True)
    with self.assertRaises(ValueError):
      next(stream)
    with self.assertRaises(ValueError):
      self.device.remove(*args, self.snapshot, self.digests)
    self.assertEqual(self.device.listing(self.owner, self.device.session(self.owner)), [SEGMENT])

  def test_switch_refuses_links_partial_writes_and_invalid_values(self):
    enable(self.device, self.http)
    switch = self.device.config / "automatic"
    with patch("os.fsync", side_effect=OSError()):
      with self.assertRaises(OSError):
        self.device.set_automatic(False)
    self.assertFalse(switch.exists())
    for value in (b"", b"1", b"true", b"1\n0"):
      switch.write_bytes(value)
      self.assertIsNone(self.device.automatic())
      with self.assertRaises(ValueError):
        drain(self.device, self.http)
    switch.unlink()
    switch.symlink_to(self.device.config / "owner.sha256")
    self.assertIsNone(self.device.automatic())
    with self.assertRaises(OSError):
      self.device.set_automatic(False)
    self.assertEqual(self.device.enrolled(), self.owner)

  def test_reject_receipt_errors_and_redirects(self):
    enable(self.device, self.http)
    receipt = {"ok": True, "filename": "qcamera.ts", "size": 3, "sha256": self.digests["qcamera.ts"], "segment": SEGMENT}
    for change in ({"sha256": None}, {"sha256": "b" * 64}, {"filename": "other"}, {"segment": "other"}, {"size": 4}, {"ok": 1}):
      self.http.put.return_value = reply(receipt | change)
      with self.assertRaises(client.ArchiveError):
        drain(self.device, self.http)
    for status in (302, 403, 429, 500, 507):
      self.http.put.return_value = reply(receipt, status)
      with self.assertRaises(client.ArchiveError):
        drain(self.device, self.http)
    for call in self.http.put.call_args_list:
      self.assertFalse(call.kwargs["allow_redirects"])
    self.assertTrue(self.segment.exists())

  def test_recheck_after_completion(self):
    enable(self.device, self.http)
    for mutation in ("lost", "restart", "disable", "missing", "reject", "pause"):
      state = {"completed": False}

      def post(url, state=state, mutation=mutation, **kwargs):
        if url.endswith("/complete"):
          self.assertFalse(kwargs["json"]["share"])
          state["completed"] = True
          if mutation == "restart":
            self.flag("IsOnroad", "1")
          elif mutation == "disable":
            (self.device.config / "owner.sha256").unlink()
          elif mutation == "pause":
            self.device.set_automatic(False)
          elif mutation == "lost":
            raise requests.Timeout()
          elif mutation == "reject":
            return reply({"ok": False})
        return reply({"ok": True, "token": "test", "archiveVersion": 1})

      def put(url, state=state, mutation=mutation, **kwargs):
        name = url.split("/")[-1]
        if state["completed"] and mutation == "missing":
          return reply({}, 404)
        return reply({"ok": True, "size": self.snapshot[name][0], "filename": name, "sha256": self.digests[name], "segment": SEGMENT})

      self.http.post.side_effect = post
      self.http.put.side_effect = put
      with self.assertRaises((ValueError, OSError, client.ArchiveError)):
        drain(self.device, self.http)
      self.assertTrue(state["completed"])
      self.assertEqual(set(self.snapshot), {f.name for f in self.segment.iterdir()})
      self.flag("IsOnroad", "0")
      (self.device.config / "owner.sha256").write_text(self.owner)
      self.device.set_automatic(True)

  def test_real_server_retry_corruption_and_full_file_set(self):
    asyncio.run(self.exercise_server())

  async def exercise_server(self):
    from dataclasses import replace
    # The ordinary allowance would not fit the rlog. Only a registered
    # session can complete, even after the first upload was interrupted.
    settings = replace(config(self.base / "server", quota=4 * 1024**2), daily_device_quota=10)
    async with TestServer(create_app(settings)) as server:
      url = str(server.make_url("/")).rstrip("/")
      with (patch.object(client, "DEFAULT_WEB_UPLOAD_URL", url), patch.object(web_upload, "DEFAULT_WEB_UPLOAD_URL", url),
            patch("tools.ssikssik_private_archive.settings.OwnerDevice", return_value=self.device)):
        await asyncio.to_thread(self.transfer, settings)

  def transfer(self, settings):
    with requests.Session() as http:
      http.trust_env = False
      with self.assertRaises(client.ArchiveError):
        enable(self.device, http)
      self.assertFalse(self.device.config.exists())
      (settings.storage_root / "ssikssik-archive-owner.sha256").write_text(registration_code(self.device))
      enable(self.device, http)
      for name in ("fcamera.hevc", "dcamera.hevc", "ecamera.hevc"):
        (self.segment / name).write_bytes(b"recorded-" + name.encode())
        self.age(self.segment / name)
      expected = {f.name: f.read_bytes() for f in self.segment.iterdir()}
      real_put = http.put
      sent = []

      def fail_after_first_upload(url, **kwargs):
        response = real_put(url, **kwargs)
        if kwargs["data"] is not None:
          sent.append(url.split("/")[-1])
          if len(sent) == 1:
            raise requests.ConnectionError()
        return response

      with patch.object(http, "put", side_effect=fail_after_first_upload):
        with self.assertRaises(requests.ConnectionError):
          drain(self.device, http)
        self.assertTrue(self.segment.exists())
        self.assertEqual(drain(self.device, http), 1)
      self.assertEqual(sorted(sent), sorted(expected))
      self.assertFalse(self.segment.exists())
      destination, = (settings.storage_root / "archive").glob("*/" + SEGMENT)
      self.assertEqual({f.name: f.read_bytes() for f in destination.iterdir()}, expected)
      with sqlite3.connect(settings.db_path) as db:
        self.assertEqual(db.execute("SELECT COUNT(*) FROM shares").fetchone()[0], 0)
      self.make_segment(SEGMENT)
      (destination / "qlog.zst").write_bytes(b"wrong")
      good = self.make_segment(ROUTE + "--3")
      self.assertEqual(drain(self.device, http), 1)
      self.assertFalse(good.exists())
      self.assertTrue(self.segment.exists())
      self.assertEqual((destination / "qlog.zst").read_bytes(), b"wrong")

  def test_stale_previous_boot_lock_is_uploaded_without_lock_file_and_cleaned(self):
    enable(self.device, self.http)
    seg = self.make_segment(ROUTE + "--30")
    for lock_name in ("rlog.lock", "qcamera.ts.lock"):
      lock = seg / lock_name
      lock.touch()
      self.age(lock, age=7200)
    # Remove the default unlocked segment so drain only handles seg.
    self.device.remove(self.owner, self.device.session(self.owner), SEGMENT, self.snapshot, self.digests)

    uploaded = []

    def put(url, **kwargs):
      name = url.split("/")[-1]
      uploaded.append(name)
      content = (seg / name).read_bytes()
      return reply({
        "ok": True,
        "size": len(content),
        "filename": name,
        "sha256": hashlib.sha256(content).hexdigest(),
        "segment": seg.name,
      })

    self.http.put.side_effect = put
    self.assertEqual(drain(self.device, self.http), 1)
    self.assertEqual(set(uploaded), {"rlog.zst", "qlog.zst", "qcamera.ts"})
    self.assertFalse(seg.exists())

  def test_worker_logs_sanitized_hold_reasons_and_skips_to_persistent_bounded_log(self):
    from . import worker as worker_mod
    from .device import StateError

    enable(self.device, self.http)
    # Sequence of outcomes across 5 loop ticks:
    # 1. StateError("waiting for monotonic offroad stability") -> logged once
    # 2. Same StateError again -> deduplicated (not spammed)
    # 3. Unsanitized ValueError with secret text -> only "ValueError" logged, secret never written
    # 4. drain returns 0 with skipped segments -> skip reason counts logged without segment names
    # 5. ArchiveError with arbitrary text -> only "ArchiveError" logged
    outcomes = [
      StateError("waiting for monotonic offroad stability"),
      StateError("waiting for monotonic offroad stability"),
      ValueError("SECRET_SERIAL_12345 https://secret.example/token=abc"),
      0,
      client.ArchiveError("SECRET_SERVER_BODY"),
    ]
    idx = {"i": 0}

    def fake_drain(dev, _http):
      item = outcomes[idx["i"]]
      idx["i"] += 1
      if isinstance(item, Exception):
        raise item
      dev.last_skip_summary = {"locked, incomplete or unknown segment": 2, "segment in use": 1}
      return item

    sleeps = []

    def fake_sleep(sec):
      sleeps.append(sec)
      if idx["i"] >= len(outcomes):
        raise KeyboardInterrupt()

    with (patch("sys.argv", ["worker"]),
          patch.object(worker_mod, "OwnerDevice", return_value=self.device),
          patch.object(worker_mod, "drain", side_effect=fake_drain),
          patch("time.sleep", side_effect=fake_sleep)):
      with self.assertRaises(KeyboardInterrupt):
        main()

    log_path = self.device.config / "worker.log"
    self.assertTrue(log_path.exists())
    lines = log_path.read_text(encoding="utf-8").splitlines()
    # Deduplicated: 4 distinct lines for 5 ticks (ticks 1 & 2 merged).
    self.assertEqual(len(lines), 4)
    joined = "\n".join(lines)
    self.assertIn("보관 보류 중 (waiting for monotonic offroad stability)", lines[0])
    self.assertIn("보관 보류 중 (ValueError)", lines[1])
    self.assertIn("locked, incomplete or unknown segment=2, segment in use=1", lines[2])
    self.assertIn("보관 재시도 대기 중 (ArchiveError)", lines[3])
    for forbidden in ("SECRET_SERIAL_12345", "secret.example", "SECRET_SERVER_BODY", "test-only", "0123456789abcdef", SEGMENT):
      self.assertNotIn(forbidden, joined)

    # Rotation caps persistent log size cleanly.
    log_path.write_bytes(b"x" * worker_mod._LOG_MAX_BYTES)
    worker_mod._append_persistent_log(self.device, "after-rotate")
    self.assertTrue((self.device.config / "worker.log.1").exists())
    self.assertEqual(log_path.read_text(encoding="utf-8").strip(), "after-rotate")

  def test_worker_loop_recovers_and_archives_after_boot_ntp_clock_jump(self):
    import struct
    from . import worker as worker_mod

    enable(self.device, self.http)
    # Simulate comma 4 boot: +3.5h NTP clock jump after manager wrote offroad flags.
    self.flag("IsOnroad", "0", age=12600)
    self.flag("IsOffroad", "1", age=12600)
    (self.shm / "msgq_managerState").write_bytes(struct.pack("<QQQ", 1, 64, 1234))
    mgr = self.proc / "5678"
    (mgr / "fd").mkdir(parents=True, exist_ok=True)
    (mgr / "cmdline").write_bytes(b"/data/openpilot/rust/bin/openpilot-manager\x00--root\x00/data/openpilot\x00")
    (mgr / "status").write_bytes(b"State:\tS (sleeping)\n")

    def put(url, **kwargs):
      name = url.split("/")[-1]
      content = (self.segment / name).read_bytes()
      return reply({
        "ok": True,
        "size": len(content),
        "filename": name,
        "sha256": hashlib.sha256(content).hexdigest(),
        "segment": self.segment.name,
      })

    self.http.put.side_effect = put
    uptimes = iter(["34.0 10.0\n", "93.0 10.0\n", "94.0 10.0\n"])
    (self.proc / "uptime").write_text(next(uptimes))

    def advance(_sec):
      try:
        (self.proc / "uptime").write_text(next(uptimes))
      except StopIteration:
        raise KeyboardInterrupt()

    with (patch("sys.argv", ["worker"]),
          patch.object(worker_mod, "OwnerDevice", return_value=self.device),
          patch.object(worker_mod.requests, "Session", return_value=Mock(__enter__=lambda s: self.http, __exit__=lambda *a: False)),
          patch("time.sleep", side_effect=advance)):
      with self.assertRaises(KeyboardInterrupt):
        main()

    self.assertFalse(self.segment.exists())
    log_text = (self.device.config / "worker.log").read_text(encoding="utf-8")
    self.assertIn("보관 보류 중 (device starting)", log_text)
    self.assertIn("보관 보류 중 (waiting for monotonic offroad stability)", log_text)
    self.assertIn("NAS 검증 후 주행 1개 구간 정리 완료", log_text)
