"""Build the standalone comma 3X / comma 4 setup ELF with a native or cross compiler."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RAYLIB = ROOT / "third_party/raylib"


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("output", type=Path)
  parser.add_argument("--cc", default="cc")
  parser.add_argument("--libdir", type=Path, default=Path("/usr/lib/aarch64-linux-gnu"))
  args = parser.parse_args()
  script = (HERE / "install.sh").read_text()
  subprocess.run(["bash", "-n", HERE / "install.sh"], check=True)
  font = (ROOT / "openpilot/selfdrive/ui/installer/inter-ascii.ttf").read_bytes()
  libs = [args.libdir / name for name in ("libGLESv2.so.2", "libEGL.so.1", "libgbm.so.1", "libdrm.so.2")]
  with tempfile.TemporaryDirectory() as tmp:
    header = Path(tmp) / "payload.h"
    header.write_text(f"static const char script[] = {json.dumps(script)};\n"
                      "static const unsigned char font_data[] = {" + ",".join(map(str, font)) + "};\n")
    binary = Path(tmp) / "installer"
    subprocess.run([*shlex.split(args.cc), "-std=gnu11", "-Os", "-Wall", "-Wextra", "-Werror", "-fPIE", "-pie", "-s",
                    "-I", tmp, "-I", RAYLIB / "include", HERE / "installer.c", RAYLIB / "larch64/libraylib.a",
                    *libs, "-lm", "-ldl", "-pthread", "-o", binary], check=True)
    data = binary.read_bytes()
    if data[:6] != b"\x7fELF\x02\x01" or data[16:20] != b"\x03\x00\xb7\x00" or script.encode() not in data:
      raise SystemExit("Expected AArch64 PIE with embedded installer")
    args.output.write_bytes(data)
    args.output.chmod(0o755)
    print(hashlib.sha256(data).hexdigest(), args.output)


if __name__ == "__main__":
  main()
