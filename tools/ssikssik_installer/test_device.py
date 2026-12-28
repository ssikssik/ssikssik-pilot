from pathlib import Path
import subprocess
import tempfile
import unittest

HERE = Path(__file__).resolve().parent


class TestDevice(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    temp = tempfile.TemporaryDirectory()
    cls.addClassCleanup(temp.cleanup)
    cls.probe = Path(temp.name) / "profile"
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", HERE, "-x", "c", "-", "-o", cls.probe],
                   input=r"""
#include <stdio.h>
#include "device.h"
int main(int argc, char **argv) {
  if (argc != 3) return 2;
  const DisplayProfile *p = display_profile(argv[1], argv[2]);
  if (!p) return 1;
  printf("%d %d %d", p->width, p->height, p->scale);
  return 0;
}
""", text=True, check=True)

  def test_supported_screens(self):
    for model, screen in [("mici", "536 240 1"), ("tizi", "2160 1080 3")]:
      for prefix in ("", "comma "):
        for version in ("20.8", "20.8-carrot-bt1"):
          with self.subTest(model=model, prefix=prefix, version=version):
            self.assertEqual(subprocess.check_output([self.probe, prefix + model, version], text=True), screen)

  def test_unsupported(self):
    for model, version in [("comma tici", "20.8"), ("", "20.8"), ("comma tizi lite", "20.8"),
                           ("comma tizi", "19.8"), ("mici", ""), ("mici", "20.80")]:
      with self.subTest(model=model, version=version):
        self.assertEqual(subprocess.run([self.probe, model, version]).returncode, 1)

  def test_launch_os_selection(self):
    for board, expected in [("comma tizi", "20.8-carrot-bt1 agnos-carrot.json"), ("comma mici", "20.8 agnos.json")]:
      result = subprocess.check_output(["bash", "-c", 'source "$1"; agnos_for_board "$2"; echo "$AGNOS_VERSION $AGNOS_MANIFEST"',
                                        "test", HERE.parents[1] / "launch_env.sh", board], text=True)
      self.assertEqual(result.strip(), expected)
