"""Regression coverage for screen 9's road, lead tint and contact shadows."""
from dataclasses import replace
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

import cluster_renderer as renderer
import cluster_scene as scene
import cluster_surround_drive as drive
import cluster_surround_surface as surface


def edge(x, end, offset=0., packed=False):
  points = (scene.Vec3(x, 0., 0.), scene.Vec3(end, 12., 0.))
  if packed:
    buf = b"".join(struct.pack("=6f", p.x, p.y, p.z, p.x + .1, p.y, p.z) for p in points)
    points = scene.PackedSide(buf, 0)
  return scene.MeshStrip(points, points, (60, 65, 70, 255), offset)


@pytest.mark.parametrize("clean", [True, False])
@pytest.mark.parametrize("packed", [True, False])
def test_asphalt_follows_shifted_and_held_road_edges(monkeypatch, clean, packed):
  monkeypatch.setattr(surface, "clean_ui_enabled", lambda: clean)
  layers = 1 if clean else 4
  edges = (edge(-4., -2., .25, packed),) * layers + (edge(4., 6., -.25, packed),) * layers
  rows = {y: (lo, hi) for y, lo, hi in surface.road_spans(edges, 3.5, .5)}
  assert rows[0.] == (-3.25, 4.25)
  assert rows[6.] == (-2.25, 5.25)
  assert rows[12.] == (-1.25, 6.25)


def test_missing_crossed_and_invalid_boundaries(monkeypatch):
  monkeypatch.setattr(surface, "clean_ui_enabled", lambda: True)
  for edges in ((), (edge(5., 7.),), (edge(-4., -2.),), (edge(-2., 4.), edge(2., -4.)),
                (edge(math.nan, 4.), edge(2., 2.))):
    rows = list(surface.road_spans(edges, None, 0.))
    assert all(math.isfinite(lo + hi) and hi - lo >= 1.8 for _, lo, hi in rows)
    assert rows[1][1] < 0. < rows[1][2]
    if len(edges) == 1:
      assert rows[-1][1] - rows[1][1] == pytest.approx(2.)
      assert rows[-1][2] - rows[1][2] == pytest.approx(2.)


def lead():
  return scene.vehicle_box(0., 12., 0., 3.6, (128, 128, 128), False, source="radarState", label="L1",
                           primary=True, model_key=7, object_kind="car", longitudinal_m=12.)


def test_lead_paint_is_only_on_screen_9_draw_copy(monkeypatch):
  r = renderer.ClusterUiRenderer()
  seen = []
  monkeypatch.setattr(r, "_draw_vehicle_marker", lambda box, **kw: seen.append(box))
  monkeypatch.setattr(r, "_draw_surround_object", lambda box: seen.append(box) or True)
  monkeypatch.setattr(r, "_uses_other_model", lambda box: False)
  v = lead()
  r._draw_vehicle(v, surround=True)
  assert seen[-1].body_color == renderer.GLASS_DOME_BODY
  r._surround_motion = object()
  for kind in ("car", "truck", "motorcycle"):
    r._draw_vehicle(replace(v, object_kind=kind), surround=True)
    assert seen[-1].body_color == scene.LEAD_BLUE
  assert v == lead()
  for changes in (dict(label="L2"), dict(label="M1"), dict(primary=False), dict(cut_in=True),
                  dict(longitudinal_m=math.nan), dict(longitudinal_m=0.), dict(longitudinal_m=None),
                  dict(object_kind="person"), dict(object_kind="cone"), dict(object_kind="bicycle")):
    r._draw_vehicle(replace(v, **changes), surround=True)
    assert seen[-1].body_color == renderer.GLASS_DOME_BODY
  r._draw_vehicle(v, surround=True, radar_source_color_mode=renderer.CLUSTER_RADAR_SOURCE_COLOR_DEFAULT + 1)
  assert seen[-1] == v


def test_floor_pass_sizes_order_and_restored_depth(monkeypatch):
  events = []
  monkeypatch.setattr(drive, "rl", SimpleNamespace(rl_draw_render_batch_active=lambda: events.append("flush"),
                      rl_disable_depth_mask=lambda: events.append("off"),
                      rl_enable_depth_mask=lambda: events.append("on")))
  monkeypatch.setattr(drive, "_footprint", lambda factory, key, v, w, h, *a: events.append((factory, w, h)))
  ego = replace(lead(), source="", primary=False)
  truck = replace(lead(), object_kind="truck")
  drive.draw_floor_effects([ego, truck], True)
  assert events == ["flush", "off", (drive._beam_quads, 1., 1.),
                    (drive._shadow_quads, ego.width_m, ego.length_m),
                    (drive._shadow_quads, *drive.SURROUND_OBJECT_SIZES["truck"][:2]), "flush", "on"]
  events.clear()
  drive.draw_floor_effects([ego], False)
  assert events[2:-2] == [(drive._shadow_quads, ego.width_m, ego.length_m)]
  shadow = drive._shadow_quads(160)
  assert 0 < len(shadow) <= 256
  assert shadow[0][1][3] == 160 and shadow[-1][2][3] == 0
