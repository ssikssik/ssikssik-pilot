"""Replay identical observations through the screen 9 Rust and reference filters."""
from dataclasses import replace
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

from cluster_live import standby_state
from cluster_scene import build_cluster_scene
from cluster_surround_motion import SurroundMotion, _MAX_ROWS


@pytest.fixture
def compare():
  native = SurroundMotion()
  if native._native is None:
    pytest.skip("screen 9 native library unavailable")
  reference = SurroundMotion()
  reference._native = None
  state = replace(standby_state(), onroad=True, gear_text="D", surround_view_active=True)
  scene = build_cluster_scene(state, surround=True)
  ego = scene.vehicles[0]

  def check(now, vehicles, camera=0):
    frame = replace(scene, vehicles=(ego, *vehicles))
    view = replace(state, camera_view_mode=camera)
    expected = reference.update(frame, view, now)
    result = native.update(frame, view, now)
    for a, b in zip(result.vehicles, expected.vehicles, strict=True):
      assert replace(a, center=b.center, forward_x=b.forward_x, forward_y=b.forward_y,
                     right_x=b.right_x, right_y=b.right_y) == b
      assert (a.center.x, a.center.y, a.forward_x, a.forward_y, a.right_x, a.right_y) == pytest.approx(
        (b.center.x, b.center.y, b.forward_x, b.forward_y, b.right_x, b.right_y), rel=0., abs=1e-11)
    return result

  return native, check, replace(ego, label="a", source="cornerRadar", longitudinal_m=12., relative_speed_mps=-3.)


def test_native_mixed_sensor_replay(compare):
  native, check, template = compare
  for i in range(90):
    vehicles = []
    for j, source in enumerate(("cornerRadar", "liveTracks", "vision", "anonymous")):
      key = j + i // 18 if j == 0 else j if j < 3 else -1
      kind = "truck" if i < 3 else "car" if i < 40 else "person" if i < 52 else "motorcycle"
      angle = math.pi + math.sin(i / 9.) * .15
      center = replace(template.center, x=3. * j + .2 * math.cos(i / 8.), y=12. - i * .05)
      vehicles.append(replace(template, model_key=key, source=source, primary=j == 2, center=center,
                              longitudinal_m=12. - i * .1, forward_x=math.sin(angle), forward_y=math.cos(angle),
                              object_kind="" if i in (18, 43, 56, 57) else kind))
    check(i / 30., reversed(vehicles) if i % 2 else vehicles, camera=i // 30)
    assert native._native is not None


@pytest.mark.parametrize("exception", ["new-class", "capacity", "duplicate"])
def test_native_fallback_preserves_pending_type(compare, exception):
  native, check, box = compare
  check(0., [replace(box, object_kind="truck")])
  car = replace(box, object_kind="car")
  check(.2, [car])
  extras = {"new-class": [replace(car, label="b", object_kind="new-type")],
            "capacity": [replace(car, label=str(i)) for i in range(_MAX_ROWS)],
            "duplicate": [car]}[exception]
  assert check(.4, [car, *extras]).vehicles[1].object_kind == "truck"
  assert native._native is None
  check(.6, [car])
  assert check(.8, [car]).vehicles[1].object_kind == "car"
  check(.9, [])
  check(1., [car])
  assert native._native is not None
