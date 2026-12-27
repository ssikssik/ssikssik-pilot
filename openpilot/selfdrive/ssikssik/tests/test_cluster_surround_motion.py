from dataclasses import replace
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

from cluster_live import standby_state
from cluster_scene import build_cluster_scene
from cluster_surround_motion import SurroundMotion


@pytest.fixture
def draw():
  state = replace(standby_state(), onroad=True, gear_text="D", surround_view_active=True)
  scene = build_cluster_scene(state, surround=True)
  ego = scene.vehicles[0]
  motion = SurroundMotion()

  def frame(now, *entries):
    vehicles = tuple(replace(ego, label=name, source="cornerRadar", model_key=-1, object_kind=kind,
                             longitudinal_m=rng, relative_speed_mps=speed, center=replace(ego.center, x=x, y=rng))
                     for name, kind, rng, x, speed in entries)
    raw = replace(scene, vehicles=(ego, *vehicles))
    result = motion.update(raw, state, now)
    assert result.vehicles[0] is ego and raw.vehicles == (ego, *vehicles)
    assert len(result.vehicles) == len(raw.vehicles)
    assert result.planned_path is raw.planned_path and result.radar_points is raw.radar_points
    for a, b in zip(result.vehicles, raw.vehicles, strict=True):
      assert (a.label, a.longitudinal_m, a.relative_speed_mps) == (b.label, b.longitudinal_m, b.relative_speed_mps)
    return result.vehicles[1:]

  return frame


def test_unique_handover_and_missing_observation(draw):
  draw(0., ("a", "motorcycle", 20.4, 3.05, -6.6))
  v, = draw(.04, ("b", "", 19.9, 3., -7.95))
  assert v.object_kind == "motorcycle"
  assert 3. < v.center.x < 3.05
  # Do not chain an unconfirmed ID to another one.
  v, = draw(.08, ("c", "", 19.7, 3., -7.95))
  assert not v.object_kind
  draw(.12, ("c", "motorcycle", 19.4, 3., -7.95))
  assert draw(.16) == ()
  assert not draw(.2, ("c", "", 18.8, 3., -7.95))[0].object_kind


def test_ambiguous_handover_and_continuing_neighbour(draw):
  draw(0., ("a", "motorcycle", 20., 3., -3.))
  assert not any(v.object_kind for v in draw(.05, ("b", "", 20., 3., -3.), ("c", "", 19.8, 2.95, -3.)))
  draw(.1, ("b", "motorcycle", 19.75, 3., -3.), ("c", "truck", 19.7, 2.95, -3.))
  assert not draw(.15, ("d", "", 19.6, 3., -3.))[0].object_kind
  draw(.2, ("d", "truck", 19.5, 3., -3.))
  new, old = draw(.25, ("e", "", 19.4, 3., -3.), ("d", "truck", 19.4, 3., -3.))
  assert not new.object_kind and old.object_kind == "truck"


@pytest.mark.parametrize("delay, entry", [
  (.05, ("a", "", 28., 3., -3.)), (.05, ("a", "", 20., -3., -3.)), (.05, ("b", "", 20., 3., 8.)),
  (.05, ("b", "", 20., 3., None)), (.5, ("a", "", 20., 3., -3.)), (-.1, ("a", "", 20., 3., -3.)),
])
def test_dont_transfer_across_jump_missing_speed_or_clock_gap(draw, delay, entry):
  draw(1., ("a", "motorcycle", 20., 3., -3.))
  assert not draw(1. + delay, entry)[0].object_kind


@pytest.mark.parametrize("fps", [5, 30, 60])
def test_vehicle_type_hold_uses_elapsed_time_not_frame_count(draw, fps):
  def kind(i, observation):
    return draw(i / fps, ("a", observation, 20., 3., 0.))[0].object_kind
  assert kind(0, "truck") == "truck"
  for i in range(1, 1 + round(.6 * fps)):
    assert kind(i, "car") == "truck"
  assert kind(i + 1, "car") == "car"
  assert kind(i + 2, "person") == "person"
  assert kind(i + 3, "motorcycle") == "motorcycle"
