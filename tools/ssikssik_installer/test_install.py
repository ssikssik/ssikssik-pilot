import os
from pathlib import Path
import subprocess
import tempfile
import unittest


class TestInstaller(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    root = Path(tmp.name).resolve()
    self.data = root / "data"
    self.data.mkdir()
    self.repo = root / "repo"
    self.repo.mkdir()
    self.live = self.data / "openpilot"
    self.backup = self.data / "openpilot.before-ssikssik"
    self.boot = self.data / "continue.sh"
    self.cache = self.data / ".openpilot_cache"
    self.git("init", "-b", "main")
    for name in ("launch_openpilot.sh", "launch_chffrplus.sh", "openpilot/system/manager/manager.py"):
      path = self.repo / name
      path.parent.mkdir(parents=True, exist_ok=True)
      path.write_text("#!/bin/bash\nexit 0\n")
      path.chmod(0o755)
      self.git("add", name)
    self.git("commit", "-m", "test")
    source = Path(__file__).with_name("install.sh").read_text()
    self.assertIn("url=https://github.com/ssikssik/ssikssik-pilot.git\nbranch=main\n", source)
    self.script = source.replace("== /data ", '== "$TEST_ROOT" ').replace(
      "https://github.com/ssikssik/ssikssik-pilot.git", self.repo.as_uri())

  def git(self, *args):
    return subprocess.check_output(["git", "-c", "user.name=Test", "-c", "user.email=test@example.invalid",
                                    "-c", "commit.gpgsign=false", *args], cwd=self.repo)

  def install(self, success=False):
    result = subprocess.run(["bash", "-c", self.script], cwd=self.data, capture_output=True,
                            env=dict(os.environ, TEST_ROOT=str(self.data)))
    self.assertEqual(result.returncode == 0, success, result.stderr)
    self.assertFalse(list(self.data.glob(".ssikssik-install.*")))

  def previous(self):
    self.live.mkdir()
    (self.live / "local").write_text("keep")
    self.cache.touch()

  def test_fresh(self):
    self.install(True)
    self.assertTrue(os.access(self.boot, os.X_OK))
    self.assertIn("exec ./launch_openpilot.sh", self.boot.read_text())
    self.assertEqual(self.git("rev-parse", "HEAD"), self.git("-C", str(self.live), "rev-parse", "HEAD"))

  def test_cache_is_never_used(self):
    self.previous()
    self.install(True)
    self.assertEqual((self.backup / "local").read_text(), "keep")
    self.assertFalse(self.cache.exists())
    self.assertFalse((self.live / "local").exists())

  def test_active_system(self):
    self.previous()
    self.boot.write_text("keep")
    self.install()
    self.assertEqual(self.boot.read_text(), "keep")
    self.assertTrue((self.live / "local").exists())

  def test_existing_backup(self):
    self.backup.mkdir()
    self.install()
    self.assertFalse(self.boot.exists())

  def test_missing_branch(self):
    self.previous()
    self.git("branch", "-m", "other")
    self.install()
    self.assertTrue((self.live / "local").exists())
    self.assertFalse(self.boot.exists())

  def test_invalid_launcher(self):
    self.git("rm", "launch_openpilot.sh")
    self.git("commit", "-m", "missing launch")
    self.install()
    self.assertFalse(self.live.exists())
    self.assertFalse(self.boot.exists())

  def test_rollback(self):
    self.previous()
    self.script = self.script.replace('mv "$stage/boot" continue.sh', 'exit 42')
    self.install()
    self.assertTrue(self.cache.exists())
    self.assertTrue((self.live / "local").exists())
    self.assertFalse(self.backup.exists())
    self.assertFalse(self.boot.exists())
