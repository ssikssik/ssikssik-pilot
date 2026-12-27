import struct
import sys
from collections import OrderedDict
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

import cluster_road as road
import cluster_scene as scene
from cluster_models import ModelPathPoint
from cluster_stock_guidance import StockTurn


POINTS = tuple(ModelPathPoint(float(i), 1.2 + i * i * 0.004) for i in range(0, 80, 2))
SPECS = ((3, (200, 200, 200), 0.02), (9, (80, 80, 80), 0.01))


def test_device_library_is_bundled():
  data = (CLUSTER_DIR / "native/libcluster_road_aarch64.so").read_bytes()
  assert data[:6] == b"\x7fELF\x02\x01"
  assert int.from_bytes(data[18:20], "little") == 183
  assert b"cluster_road_v1\0" in data
  assert b"cluster_path_v1\0" in data
  assert b"cluster_frame_v1\0" in data
  assert b"cluster_frame_size_v1\0" in data
  assert b"rust_eh_personality" not in data


def test_missing_library_is_only_checked_once(monkeypatch):
  attempts = []

  def unavailable(path):
    attempts.append(path)
    raise OSError("missing")

  monkeypatch.setattr(road.sys, "platform", "linux")
  monkeypatch.setattr(road.platform, "machine", lambda: "aarch64")
  monkeypatch.setattr(road, "_bind", unavailable)
  road._binding.cache_clear()
  try:
    assert road._binding() is None
    assert road._binding() is None
    assert len(attempts) == 1
  finally:
    road._binding.cache_clear()


def test_layer_stride_and_lifetime(monkeypatch):
  sequence = iter((0, 100))

  def build(points, count, specs, layers, output, cap, start, end, scale, ego, rear, dash, gap, extend):
    assert (count, layers, extend) == (len(POINTS), 2, 1)
    assert points[:2] == [POINTS[0].lateral_m, POINTS[0].forward_m]
    assert specs[:4] == pytest.approx([0.04, 0.02, 0.099, 0.01])
    base = next(sequence)
    for i in range(layers):
      offset = i * cap * 6
      output[offset:offset + 12] = [base + 20 * i + j for j in range(12)]
    return 2

  monkeypatch.setattr(road, "_binding", lambda: SimpleNamespace(cluster_road_v1=build))
  args = (POINTS, scene.model_line_geometry_specs(SPECS), -10., 60., 1., 2., -1., 3., 4., True)
  saved = road.model_strips(*args)
  fresh = road.model_strips(*args)
  assert saved == (struct.pack("=12f", *range(12)), struct.pack("=12f", *range(20, 32)))
  assert fresh[0] == struct.pack("=12f", *range(100, 112))


def test_invalid_sizes_and_native_overflow(monkeypatch):
  calls = []

  def full(*args):
    calls.append(1)
    return -2

  monkeypatch.setattr(road, "_binding", lambda: SimpleNamespace(cluster_road_v1=full))
  params = (-5., 80., 1., 2., -1., 3., 4., False)
  specs = scene.model_line_geometry_specs(SPECS)
  for pts, layers in (((), specs), (POINTS * 7, specs), (POINTS, specs * 5), (POINTS, ())):
    assert road.model_strips(pts, layers, *params) is None
  assert calls == []
  assert road.model_strips(POINTS, specs, *params) is None
  assert calls == [1]


def test_packed_merge_preserves_gap_and_offsets():
  def make(start):
    data = struct.pack("=12f", *range(start, start + 12))
    return scene.MeshStrip(scene.PackedSide(data, 0), scene.PackedSide(data, 12), (255, 255, 255))

  a, b = make(0), make(20)
  merged = scene.cached_or_merged_mesh_strip((a, b))
  assert len(merged.left) == 6
  assert merged.left[2:4] == merged.right[2:4] == (a.right[-1], b.left[0])
  assert merged.right[-1] == scene.Vec3(29., 30., 31.)
  with pytest.raises(IndexError):
    _ = merged.left[-7]
  assert merged.packed_vertices is not None
  assert scene.cached_or_merged_mesh_strip((a, b)).left is merged.left


def vertices(groups):
  return tuple(tuple(b"".join(struct.pack("=fff", p.x, p.y, p.z) for pair in zip(s.left, s.right, strict=True) for p in pair)
                     for s in layer) for layer in groups)


@pytest.mark.parametrize("style", ["solid", "dashed"])
@pytest.mark.parametrize("extend", [True, False])
def test_native_or_fallback_matches_reference(monkeypatch, style, extend):
  monkeypatch.setattr(scene, "_MODEL_LINE_STRIP_GROUP_CACHE", OrderedDict())
  args = (POINTS, -10., 60., SPECS, style, extend, 0.75)
  expected = scene.cached_model_line_strip_groups(*args)
  actual = scene.cached_model_line_strip_groups(*args, packed=True)
  assert vertices(actual) == vertices(expected)
  if road._binding() is not None:
    assert actual[0][0].packed_vertices == vertices(expected)[0][0]
  assert expected[0][0].packed_vertices is None


def test_native_rejection_retries_in_python_and_keeps_camera_cache_separate(monkeypatch):
  monkeypatch.setattr(scene, "_MODEL_LINE_STRIP_GROUP_CACHE", OrderedDict())
  calls = []

  def fail(*args):
    calls.append(1)
    return -2

  monkeypatch.setattr(road, "_binding", lambda: SimpleNamespace(cluster_road_v1=fail))
  args = (POINTS, -10., 60., SPECS, "dashed", True)
  expected = scene.cached_model_line_strip_groups(*args)
  assert calls == []
  assert scene.cached_model_line_strip_groups(*args, packed=True) == expected
  assert scene.cached_model_line_strip_groups(*args, packed=True) == expected
  assert calls == [1]


def test_path_matches_python_at_draw_precision(monkeypatch):
  from cluster_live import standby_state
  state = replace(standby_state(), model_path=POINTS, camera_view_mode=0, stock_turn=None)
  args = (state, 3.6, (), scene.LIGHT_CLUSTER_THEME)
  native = scene.surround_path_strips(*args)
  if hasattr(road._binding(), "cluster_path_v1"):
    assert native[0].packed_vertices is not None
  # An older library might have lane support only.
  monkeypatch.setattr(road, "_binding", lambda: SimpleNamespace(cluster_road_v1=None))
  expected = scene.surround_path_strips(*args)
  assert expected[0].packed_vertices is None
  assert vertices((native,)) == vertices((expected,))


def test_path_does_not_accept_incomplete_or_varying_height_output(monkeypatch):
  calls = []

  def partial(points, count, output, capacity, width, taper, height):
    calls.append(count)
    return count - 1

  monkeypatch.setattr(road, "_binding", lambda: SimpleNamespace(cluster_path_v1=partial))
  pts = (scene.Vec3(0., 0.), scene.Vec3(0., 5.))
  assert road.tapered_path(pts, 1.35, 0.78) is None
  assert road.tapered_path(pts + (scene.Vec3(0., 7., 1.),), 1.35, 0.78) is None
  assert calls == [2]


def test_route_overlay_precision_survives_scene_reuse(monkeypatch):
  from cluster_config import CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA
  from cluster_live import standby_state
  from cluster_renderer import ClusterUiRenderer

  monkeypatch.setattr(road, "tapered_path", lambda pts, *args: bytes(len(pts) * road.PAIR_BYTES))
  renderer = ClusterUiRenderer(screen_mode=8)
  state = replace(standby_state(), model_path=POINTS, lanes=(), lane_change_phase="idle", camera_view_mode=0,
                  stock_turn=None, external_nav_active=False, car_fingerprint="")

  def path(st):
    return renderer._scene_for_state(st, False, scene.LIGHT_CLUSTER_THEME, surround=True).planned_path[0]

  far = replace(state, stock_turn=StockTurn(2, 45.1, path_fresh=True))
  near = replace(state, stock_turn=StockTurn(2, 45., path_fresh=True))
  assert scene.cluster_scene_state_key(far) == scene.cluster_scene_state_key(state)
  assert scene.cluster_scene_state_key(far) != scene.cluster_scene_state_key(near)
  assert scene.cluster_scene_state_key(near) == scene.cluster_scene_state_key(replace(near, stock_turn=StockTurn(2, 12., path_fresh=True)))
  assert path(far).packed_vertices is not None
  assert path(near).packed_vertices is None
  assert path(state).packed_vertices is not None
  assert path(replace(state, camera_view_mode=CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA)).packed_vertices is None
