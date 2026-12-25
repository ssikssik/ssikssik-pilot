import ctypes as ct
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

import pytest

CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

import cluster_effects as effects
import cluster_k8_lamps as lamps
import cluster_renderer as renderer
import cluster_scene as scene


def test_effects_abi():
  data = (CLUSTER_DIR / "native/libcluster_effects_aarch64.so").read_bytes()
  assert data[:6] == b"\x7fELF\x02\x01"
  assert int.from_bytes(data[18:20], "little") == 183
  assert b"cluster_radial_v1\0" in data and b"cluster_quads_v1\0" in data
  assert b"rust_eh_personality" not in data
  assert ct.sizeof(effects._Quad) == 104 and ct.sizeof(effects._Band) == 16


def test_missing_library_is_cached(monkeypatch):
  calls = []

  def missing(*args):
    calls.append(args)
    raise OSError("unavailable")

  monkeypatch.setattr(effects.sys, "platform", "linux")
  monkeypatch.setattr(effects.platform, "machine", lambda: "aarch64")
  monkeypatch.setitem(sys.modules, "raylib", SimpleNamespace())
  monkeypatch.setattr(effects, "_bind", missing)
  effects._binding.cache_clear()
  try:
    assert effects._binding() is None
    assert effects._binding() is None
    assert len(calls) == 1
  finally:
    effects._binding.cache_clear()


@pytest.mark.parametrize("result", [0, -1])
def test_native_batches_close_before_fallback(monkeypatch, result):
  calls = []
  rl = SimpleNamespace(raylib=object(), RL_TRIANGLES=4, rl_begin=calls.append, rl_end=lambda: calls.append("end"))

  def quads(faces, count, transform, vertex, color):
    assert count == 7 and (vertex, color) == (11, 12)
    assert tuple(faces[0].near) == (47, 54, 64, 255)
    assert tuple(faces[-1].far) == (23, 30, 40, 255)
    assert tuple(transform) == (0., 0., 1., 0., 0., 1., 1., 1., 0., 1.)
    calls.append("quads")
    return result

  def radial(rim, count, bands, layers, transform, vertex, color):
    assert (count, layers) == (41, 5)
    assert [b.color[3] for b in bands] == [144, 111, 56, 19, 0]
    assert tuple(transform[6:]) == (.011, 0., -2., 1.38, .80)
    calls.append("radial")
    return result

  lib = SimpleNamespace(cluster_quads_v1=quads, cluster_radial_v1=radial)
  monkeypatch.setattr(effects, "_binding", lambda: (rl.raylib, lib, 11, 12))
  car = scene.vehicle_box(0., 8., 0., 3.6, (110, 100, 90), False)
  assert effects.draw_quads(rl, renderer._ground_quads, ((47, 54, 64), (23, 30, 40)),
                            (0., 0., 1., 0., 0., 1., 1., 1., 0., 1.)) == (result == 0)
  assert effects.draw_radial(rl, car, .011, (0., -2.), (1.38, .8), lamps._GROUND_GLOW_RIM,
                             lamps._GROUND_GLOW_FALLOFF, (255, 51, 64), 144) == (result == 0)
  assert calls == [4, "quads", "end", 4, "radial", "end"]


@pytest.mark.parametrize("levels,expected", [((0, 0, True), 24), ((1, 0, False), 27),
                                               ((0, 4, False), 36), ((4, 4, True), 96)])
def test_lamp_output_and_draw_order(monkeypatch, levels, expected):
  # Capture the actual scalar graphics API even on headless ARM builds.
  binding = effects._binding()
  car = scene.vehicle_box_with_road_heading(scene.vehicle_box(0., 8., 0., 3.6, (110, 100, 90), False), .23)
  calls, vertices, colors = [], [], []

  def set_color(*rgba):
    colors.append(bytes(rgba))

  def vertex(x, y, z):
    vertices.append(struct.pack("=fff", x, y, z) + colors[-1])

  def quad(a, b, c, d, rgb):
    set_color(*rgb)
    for p in (a, b, c, a, c, d):
      vertex(p.x, p.y, p.z)

  rl = SimpleNamespace(raylib=object(), rl_vertex3f=vertex, rl_color4ub=set_color, RL_TRIANGLES=4,
                       rl_begin=lambda _: None, rl_end=lambda: None, rl_draw_render_batch_active=lambda: calls.append("flush"),
                       rl_disable_backface_culling=lambda: calls.append("off"), rl_enable_backface_culling=lambda: calls.append("on"),
                       rl_disable_depth_mask=lambda: calls.append("off"), rl_enable_depth_mask=lambda: calls.append("on"))
  monkeypatch.setattr(lamps, "rl", rl)
  monkeypatch.setattr(renderer, "rl", rl)

  def draw():
    vertices.clear()
    calls.clear()
    lamps.draw_k8_rear_lamps(SimpleNamespace(_draw_quad=quad), car, levels, surround=True)
    assert len(vertices) == 6 * expected
    lamps.draw_k8_ground_lights(car, levels, -.03)
    assert len(vertices) == 6 * expected + 840 * sum(map(bool, levels))
    assert calls == ["flush", "off", "flush", "on"] * 2
    renderer.ClusterUiRenderer._draw_vehicle_shadow(None, car, soft=True)
    renderer.ClusterUiRenderer._draw_ground(None, renderer.SURROUND_DRIVE_DARK_THEME)
    return tuple(vertices)

  monkeypatch.setattr(effects, "_binding", lambda: None)
  reference = draw()
  assert len(reference) == 6 * expected + 840 * sum(map(bool, levels)) + 36 + 42
  if binding is not None:
    v = ct.CFUNCTYPE(None, ct.c_float, ct.c_float, ct.c_float)(vertex)
    c = ct.CFUNCTYPE(None, ct.c_uint8, ct.c_uint8, ct.c_uint8, ct.c_uint8)(set_color)
    monkeypatch.setattr(effects, "_binding", lambda: (rl.raylib, binding[1], v, c))
    assert draw() == reference
