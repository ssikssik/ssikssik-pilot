import ctypes as ct
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ssikssik.cluster import cluster_sedan as sedan


def mesh():
  points = [SimpleNamespace(x=x, y=y, z=0.5) for x, y in ((0, 0), (1, 0), (1, 1), (0, 1))]
  return points, [(0, 1, 2, 3, (200, 100, 50, 255))], [(0, 3)]


def test_device_library_is_bundled():
  data = (Path(sedan.__file__).parent / "native/libcluster_sedan_aarch64.so").read_bytes()
  assert data[:6] == b"\x7fELF\x02\x01"
  assert int.from_bytes(data[18:20], "little") == 183  # AArch64
  assert b"cluster_sedan_v1\0" in data


def test_missing_library_falls_back_once(monkeypatch):
  import sys

  attempts = []

  def unavailable(*args):
    attempts.append(args)
    raise OSError("unavailable")

  monkeypatch.setattr(sedan.sys, "platform", "linux")
  monkeypatch.setattr(sedan.platform, "machine", lambda: "aarch64")
  monkeypatch.setitem(sys.modules, "raylib", SimpleNamespace())
  monkeypatch.setattr(sedan, "_bind", unavailable)
  sedan._binding.cache_clear()
  try:
    for _ in range(2):
      assert sedan.draw_sedan_batch(SimpleNamespace(ffi=True), mesh, (), ()) is None
    assert len(attempts) == 1
  finally:
    sedan._binding.cache_clear()


@pytest.mark.parametrize("result", [0, -2])
def test_sedan_batch_closes_before_outline_or_fallback(monkeypatch, result):
  events = []
  rl = SimpleNamespace(ffi=True, RL_QUADS=7, rl_begin=events.append, rl_end=lambda: events.append("end"))

  def draw(local, count, faces, panels, world, *args):
    assert count == 4 and panels == 1
    assert tuple(faces[0].indices) == (0, 1, 2, 3)
    assert tuple(faces[0].color) == (200, 100, 50, 255)
    assert args == (3., 4., 1., 0., 0., 1., 101, 102)
    assert ct.addressof(local) != ct.addressof(world)
    world[3][:] = (3., 5., .5)
    events.append("draw")
    return result

  monkeypatch.setattr(sedan, "_binding", lambda: (draw, 101, 102))
  batch = sedan.draw_sedan_batch(rl, mesh, (), (3., 4., 1., 0., 0., 1.))
  assert events == [7, "draw", "end"]
  if result:
    assert batch is None
  else:
    points, edges = batch
    assert tuple(points[3]) == (3., 5., .5)
    assert edges == [(0, 3)]
