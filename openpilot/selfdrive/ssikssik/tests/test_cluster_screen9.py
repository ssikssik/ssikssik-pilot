"""Check the shipped device binary even on hosts using the reference path."""
from pathlib import Path
import sys

CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

import cluster_screen9


def test_screen9_device_library():
  data = (CLUSTER_DIR / "native/libcluster_screen9_aarch64.so").read_bytes()
  assert data[:6] == b"\x7fELF\x02\x01"
  assert int.from_bytes(data[18:20], "little") == 183
  assert b"cluster9_abi\0" in data
  for name in ("motion", "surface", "floor", "floor_templates", "cue", "warning", "pulse",
               "wash", "command", "hud", "glow"):
    assert f"cluster9_{name}_v1\0".encode() in data


def test_screen9_missing_library_uses_cached_fallback(monkeypatch):
  attempts = []

  def unavailable():
    attempts.append(True)
    raise OSError("unavailable")

  monkeypatch.setattr(cluster_screen9, "_load", unavailable)
  cluster_screen9.native_screen9.cache_clear()
  try:
    assert cluster_screen9.native_screen9() is None
    assert cluster_screen9.native_screen9() is None
    assert len(attempts) == 1
  finally:
    cluster_screen9.native_screen9.cache_clear()
