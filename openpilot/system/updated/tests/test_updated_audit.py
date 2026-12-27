import importlib.util
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch


def _load_updated_module():
  try:
    from openpilot.system.updated import updated
    return updated, False
  except ModuleNotFoundError:
    path = Path(__file__).resolve().parents[1] / "updated.py"
    stubs: dict[str, ModuleType] = {}

    def ensure_stub(name: str, **attrs):
      mod = ModuleType(name)
      for key, value in attrs.items():
        setattr(mod, key, value)
      stubs[name] = mod
      return mod

    ensure_stub("psutil", LINUX=False, Process=MagicMock())
    ensure_stub("openpilot.common.basedir", BASEDIR="/tmp/openpilot")
    ensure_stub("openpilot.common.params", Params=MagicMock())
    ensure_stub("openpilot.common.time_helpers", system_time_valid=lambda: True)
    ensure_stub("openpilot.common.markdown", parse_markdown=lambda text: text)
    ensure_stub("openpilot.common.swaglog", cloudlog=MagicMock())
    ensure_stub("openpilot.selfdrive.selfdrived.alertmanager", set_offroad_alert=MagicMock())
    ensure_stub("openpilot.system.hardware", AGNOS=False, HARDWARE=SimpleNamespace(get_device_type=lambda: "pc"))
    ensure_stub("openpilot.system.version", get_build_metadata=MagicMock())
    ensure_stub("openpilot.system.updated.process", run=MagicMock())

    spec = importlib.util.spec_from_file_location("_updated_audit_under_test", path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
      spec.loader.exec_module(module)
    return module, True


updated, _STUBBED = _load_updated_module()


class TestUpdatedAuditFixes(unittest.TestCase):
  def test_wait_time_helper_preserves_fetch_when_check_arrives_after(self):
    with patch.object(updated.signal, "signal"):
      helper = updated.WaitTimeHelper()
      helper.update_now(0, None)
      helper.check_now(0, None)
      helper.check_now(0, None)
      self.assertEqual(helper.take_request(), updated.UserRequest.FETCH)
      self.assertEqual(helper.take_request(), updated.UserRequest.NONE)

      helper.check_now(0, None)
      self.assertEqual(helper.take_request(), updated.UserRequest.CHECK)
      self.assertEqual(helper.take_request(), updated.UserRequest.NONE)

  def test_deleted_remote_branch_is_not_reported_as_update(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      merged = root / "merged"
      finalized = root / "finalized"
      merged.mkdir()
      finalized.mkdir()
      (finalized / ".overlay_consistent").touch()

      updater = updated.Updater()
      updater.params = SimpleNamespace(get=lambda key: "missing-branch" if key == "UpdaterTargetBranch" else None)
      updater.branches = {"main": "1" * 40}
      updater.get_commit_hash = lambda path: "1" * 40
      updater.get_branch = lambda path: "missing-branch"

      with patch.object(updated, "OVERLAY_MERGED", str(merged)), \
           patch.object(updated, "FINALIZED", str(finalized)), \
           patch.object(updated, "BASEDIR", str(root)):
        self.assertFalse(updater.update_available)
        self.assertFalse(updater.update_ready)
        self.assertNotIn("missing-branch", updater.branches)

  def test_main_loads_persisted_update_failed_count(self):
    class StopLoop(BaseException):
      pass

    values = {"IsOffroad": True, "IsOnroad": False, "UpdateFailedCount": 3}
    params = SimpleNamespace(
      get_bool=lambda key: values.get(key, False),
      get=values.get,
      put=values.__setitem__,
    )
    observed = {}
    fake_updater = MagicMock()
    fake_updater.set_params.side_effect = lambda ok, failed, exc: observed.setdefault("failed", failed)
    fake_wake = MagicMock()
    fake_wake.sleep.side_effect = StopLoop()

    with tempfile.TemporaryDirectory() as tmp, \
         patch.object(updated, "Params", lambda: params), \
         patch.object(updated.os, "setpgrp"), \
         patch.object(updated, "LOCK_FILE", str(Path(tmp) / "lock")), \
         patch.object(updated, "STAGING_ROOT", tmp), \
         patch.object(updated, "OVERLAY_INIT", Path(tmp) / ".overlay_init"), \
         patch.object(updated, "set_consistent_flag"), \
         patch.object(updated, "init_overlay"), \
         patch.object(updated, "system_time_valid", lambda: True), \
         patch.object(updated, "WaitTimeHelper", lambda: fake_wake), \
         patch.object(updated, "Updater", lambda: fake_updater):
      with self.assertRaises(StopLoop):
        updated.main()

    self.assertEqual(observed["failed"], 3)

  def test_fetch_update_uses_blobless_fetch_and_preserves_commit_history(self):
    calls: list[list[str]] = []

    def fake_run(cmd, cwd, allowed=None):
      calls.append(list(cmd))
      return ""

    updater = updated.Updater()
    updater.params = SimpleNamespace(
      get=lambda k: "main" if k == "UpdaterTargetBranch" else None,
      put=lambda k, v: None,
      put_bool=lambda k, v: None,
    )

    with patch.object(updated, "run", side_effect=fake_run), \
         patch.object(updated, "setup_git_options"), \
         patch.object(updated, "set_consistent_flag"), \
         patch.object(updated, "finalize_update"), \
         patch.object(updated, "AGNOS", False):
      updater.fetch_update()

    self.assertIn(["git", "fetch", "--filter=blob:none", "origin", "main"], calls)


if __name__ == "__main__":
  unittest.main()
