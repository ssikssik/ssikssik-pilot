"""Compare every screen 9 asphalt vertex and color without a live graphics context."""
import ctypes as ct
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

import cluster_scene as scene
import cluster_surround_surface as surface


def edge(xs, offset, packed):
  points = tuple(scene.Vec3(x, y, 0.) for x, y in zip(xs, [-1., 3., 3., 2., 15., 75.]))
  if packed is not None:
    raw = b"".join(struct.pack("=6f", p.x, p.y, 0., p.x + 0.2, p.y, 0.) for p in points)
    points = scene.PackedSide(raw, packed)
  return scene.MeshStrip(points, points, (50, 60, 70, 255), offset)


@pytest.fixture
def draw(monkeypatch):
  if surface.native_screen9() is None:
    pytest.skip("screen 9 native library unavailable")
  binding = surface._binding()
  assert binding is not None
  raylib, render, _, _ = binding
  events = []
  mock = SimpleNamespace(raylib=raylib, RL_TRIANGLES=4, rl_begin=lambda mode: events.append("begin"),
                         rl_end=lambda: events.append("end"))
  monkeypatch.setattr(surface, "rl", mock)

  def vertex(x, y, z):
    events.append(struct.pack("=fff", x, y, z))

  def color(*rgba):
    events.append(bytes(rgba))

  monkeypatch.setattr(surface, "batch_vertex_functions", lambda rl: (vertex, color))
  native_vertex = ct.CFUNCTYPE(None, ct.c_float, ct.c_float, ct.c_float)(vertex)
  native_color = ct.CFUNCTYPE(None, ct.c_uint8, ct.c_uint8, ct.c_uint8, ct.c_uint8)(color)
  mock_binding = (raylib, render, native_vertex, native_color)
  monkeypatch.setattr(surface, "_binding", lambda: mock_binding)
  return events, render, native_vertex, native_color


@pytest.mark.parametrize("clean", [True, False])
@pytest.mark.parametrize("packed", [None, 0, 12])
def test_native_asphalt_matches_python(draw, monkeypatch, clean, packed):
  events, *_ = draw
  monkeypatch.setattr(surface, "clean_ui_enabled", lambda: clean)
  left = edge([-4., -3., 22., 30., 2., -0.2], 0.19, packed)
  right = edge([4., 5., 22., 30., 8., 9.], -0.04, packed)
  missing = edge([math.nan] * 6, 0., packed)
  for sides in [(), (left,), (right,), (left, right), (right, left), (left, missing), (missing, right)]:
    edges = tuple(line for s in sides for line in ((s,) if clean else (missing, missing, s, missing)))
    for width, bg, road in [(None, (8, 12, 18), (28, 65, 87)), (5.1, (240, 244, 248), (203, 127, 51))]:
      params = (edges, width, 0.625, SimpleNamespace(road=road, bg=bg), -0.004)
      events.clear()
      assert surface._native_asphalt(*params)
      assert len(events) == 2 + 2 * 480
      native = events.copy()
      events.clear()
      with monkeypatch.context() as fallback:
        fallback.setattr(surface, "_binding", lambda: None)
        surface.draw_asphalt(*params)
      assert native == events


def test_native_asphalt_rejects_invalid_buffers_before_draw(draw):
  events, render, vertex, color = draw
  palette = bytes((0, 0, 0, 1, 2, 3))
  for raw, length, offset in [(None, 24, 0), (bytes(24), 24, 4), (bytes(23), 23, 0), (bytes(24 * 513), 24 * 513, 0)]:
    edge_data = surface._Edge(raw, length, offset, 0.)
    assert render(ct.byref(edge_data), 1, 3.6, 0., 0., palette, vertex, color) != 0
  assert render(None, 1, 3.6, 0., 0., palette, vertex, color) != 0
  assert render(None, 0, 3.6, 0., 0., None, vertex, color) != 0
  assert render(None, 0, 3.6, 0., 0., palette, None, color) != 0
  assert not events
