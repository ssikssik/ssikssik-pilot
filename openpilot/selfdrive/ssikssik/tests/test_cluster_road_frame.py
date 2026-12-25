"""The optional Rust frame must match screen 8 even when geometry is cached."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))
import cluster_road as road
import cluster_scene as scene
from cluster_live import standby_state
from cluster_models import LaneMarking, ModelPathPoint, RadarPoint
from cluster_stock_guidance import StockLanes
from cluster_surround_lines import LaneHint, RoadLines, StoppedRoadLines
from cluster_surround_signals import SurroundSignals


def test_missing_or_incompatible_frame_keeps_reference(monkeypatch):
  for lib in (None, SimpleNamespace(cluster_road_v1=1),
              SimpleNamespace(cluster_frame_size_v1=lambda: 0, cluster_frame_v1=1)):
    monkeypatch.setattr(road, "_binding", lambda: lib)
    assert road.SurroundFrame.create() is None


def test_fused_call_advances_once_and_never_reuses_incomplete_path(monkeypatch):
  calls = []

  def step(storage, reset, args, tracks, count, result, points, n, out, capacity):
    calls.append((reset, args[0], n))
    result[:] = (2., 0., 3., .25, .7)
    if n:
      assert args[21:24] == [1.35, .78, .25]
      return -1
    return 0

  lib = SimpleNamespace(cluster_frame_size_v1=lambda: 176, cluster_frame_v1=step, cluster_path_v1=1)
  monkeypatch.setattr(road, "_binding", lambda: lib)
  f = road.SurroundFrame.create()
  st = replace(standby_state(), speed_kph=38.)
  sc = RoadLines(0., (), ())
  for i in range(3):
    assert f.begin(st, StockLanes(2), i/30, (True, True), True, False)
    if i == 0:
      pts = (scene.Vec3(0., 0., .25), scene.Vec3(0., 5., .25))
      assert road.tapered_path(pts, 1.35, .78, f) is None
    assert f.finish(sc) is f
    assert (f.hint, f.sides, f.age, f.level) == (2, (True, True), .25, .7)
    if i == 1:
      f.reset()
  assert calls == [(True, 0., 2), (False, 1/30, 0), (True, 2/30, 0)]


def test_only_reuse_when_lines_and_edges_are_guaranteed_visible():
  points = tuple(ModelPathPoint(float(i), 1.) for i in range(20))
  line = LaneMarking(-.5, (255, 255, 255), "dashed", True, 5, points)
  st = replace(standby_state(), lanes=(line,), left_road_edge_points=points, right_road_edge_points=())
  frozen = RoadLines(0., (1,), (1,))

  def reuse(state, limit=35.):
    return scene._can_reuse_stopped_lines(state, frozen, -12., limit, 1.)

  assert reuse(st)
  assert not reuse(st, 5.)
  assert not reuse(replace(st, lanes=(replace(line, visible=False),)))
  assert not reuse(replace(st, left_road_edge_points=points[:1]))
  assert not reuse(replace(st, lanes=(replace(line, model_points=points[:1]),)))


@pytest.mark.parametrize("fps", [5, 15, 30, 60])
def test_native_frame_matches_reference_through_layout_changes_and_crossings(fps):
  f = road.SurroundFrame.create()
  if f is None:
    pytest.skip("requires the optional cluster road library for this CPU")
  ref, lines, pulse = LaneHint(), StoppedRoadLines(), SurroundSignals()
  radar = tuple(RadarPoint(str(i), 12., -3. * i, "cornerRadar", absolute_speed_kph=7., valid=1) for i in (1, 2))
  st = replace(standby_state(), speed_kph=12., lane_width_m=3., left_road_edge_distance_m=6.,
               right_road_edge_distance_m=.7, extra_left_lane_visible=True, radar_points=radar)
  for i in range(9 * fps):
    t = i / fps
    lights = (t < 2.1, 1.2 <= t < 4.5)
    lanes = StockLanes(2, 2, estimated=True)
    state = st
    if 2. <= t < 5.:
      state = replace(st, speed_kph=.1)
    elif t >= 5.:
      lanes = StockLanes(3, 2) if t < 5.5 else StockLanes(3)
      state = replace(st, extra_left_lane_visible=False, left_road_edge_distance_m=3. if t < 6. else 6.,
                      right_road_edge_distance_m=3. if t < 6. else 0., radar_points=(), right_signal=True,
                      lane_change_phase="changing" if 5.6 <= t < 6. else "off",
                      lane_change="right", camera_lane_center_offset_m=-1.1 if t < 6. else .65)
    if i == 7 * fps:
      lanes = None
    sc = RoadLines(t, (t,), () if 2.8 <= t < 3.8 else (t,))
    dark = t < 4.
    assert f.begin(state, lanes, t, lights, dark, False)
    assert f.finish(sc) is f
    assert f.hint == ref.update(state, lanes, t)
    assert f.held == lines.update(state, sc, t, dark)
    assert (f.age, f.level) == pytest.approx(pulse.update(t, lights), abs=1e-12)
    assert f.sides == pulse.sides
