import math

import pytest

from openpilot.selfdrive.ssikssik.gentle_turn import PLAIN_LEFT_DISPLAY_TYPE, GentleTurn, T_IDXS


def path(speed=13., radius=120., heading=40.):
  """A camera path at speed m/s that bends with radius (positive: right) for heading degrees."""
  end = math.radians(heading) * abs(radius) / speed
  return [t * speed for t in T_IDXS], [speed] * 33, [speed / radius if t <= end else 0. for t in T_IDXS]


def run(model, cue=(2, 0x42), distance=60.):
  turn = GentleTurn()
  return [turn.update(i * 0.05, cue, distance, model) for i in range(20)][-1]


def test_a_wide_bend_past_the_guided_point_is_gentle():
  assert run(path()) == pytest.approx(3.6 * math.sqrt(1.6 * 120.))
  assert run(path(radius=-120.), (1, 0x47)) == run(path())
  assert run(path(radius=250.)) == 55.


@pytest.mark.parametrize("model, distance", [
  (path(radius=-120.), 60.), (path(heading=15.), 60.), (path(radius=60., heading=60.), 60.), (path(speed=9.), 60.),
  (path(), 120.), (path(), 0.), (path(speed=25., radius=200.), 161.), (([], [], []), 60.), (None, 60.),
  ((path()[0], path()[1], [math.nan] * 33), 60.),
])
def test_anything_else_keeps_the_low_speed(model, distance):
  assert run(model, distance=distance) == 0.


def test_gentle_speed_needs_confirmation_never_rises_and_ends_without_the_path():
  turn, cue = GentleTurn(), (2, 0x42)
  assert turn.update(0., cue, 80., path()) == 0.
  assert turn.update(0.35, cue, 76., path()) == 0.
  first = turn.update(0.45, cue, 75., path())
  tighter = turn.update(0.5, cue, 74., path(radius=105.))
  assert first > 45. and tighter < first
  assert turn.update(0.55, cue, 73., path(radius=140.)) == tighter
  assert turn.update(0.75, cue, 71., None) == tighter
  assert turn.update(0.85, cue, 70., None) == 0.


def test_a_bend_that_ends_before_the_guided_point_is_not_the_guided_one():
  assert run(path(speed=15., radius=130., heading=28.), distance=120.) == 0.
  x, velocity, _ = path()
  bends_back = [13. / 120. if s < 65. else -13. / 120. if s < 114. else 0. for s in x]
  later = [13. / 120. if s > 95. else 0. for s in x]
  assert run((x, velocity, bends_back), distance=70.) == 0.
  assert run((x, velocity, later), distance=30.) == 0.


def test_one_camera_path_is_not_a_confirmation():
  turn, cue = GentleTurn(), (2, 0x42)
  assert turn.update(0., cue, 72., path()) == 0.
  assert all(turn.update(i * 0.05, cue, 72., None) == 0. for i in range(1, 20))
  assert turn.update(1., cue, 72., path()) == 0.


@pytest.mark.parametrize("model", [
  (path()[0], path()[1], [math.nan] * 33), path(radius=-120.), path(radius=40., heading=90.), path(speed=8.),
])
def test_contradicting_path_ends_the_gentle_speed_at_once(model):
  turn, cue = GentleTurn(), (2, 0x42)
  turn.update(0., cue, 72., path())
  assert turn.update(0.45, cue, 71., path()) > 45.
  assert turn.update(0.5, cue, 70., model) == 0.


@pytest.mark.parametrize("time, cue, distance", [(1.5, (2, 0x43), 70.), (1.5, (2, 0x42), 160.), (1.5, None, 70.), (2.5, (2, 0x42), 60.)])
def test_a_new_cue_or_a_time_gap_starts_over(time, cue, distance):
  turn = GentleTurn()
  turn.update(1., (2, 0x42), 72., path())
  assert turn.update(1.45, (2, 0x42), 71., path()) > 0.
  assert turn.update(time, cue, distance, path()) == 0.


def run_left(model, distance=40., ticks=25):
  turn = GentleTurn()
  return [turn.update(i * 0.05, (1, PLAIN_LEFT_DISPLAY_TYPE), distance, model) for i in range(ticks)][-1]


def test_a_plain_left_turn_is_eased_when_the_camera_sees_it_turn_wide():
  wide = pytest.approx(3.6 * math.sqrt(1.93 * 50.))
  model = path(speed=6., radius=-50., heading=60.)
  assert run_left(model) == wide
  assert run_left(model, ticks=18) == 0.  # not confirmed yet
  assert run_left(path(speed=6., radius=-100., heading=60.)) == 40.
  assert run_left(path(speed=10., radius=-45., heading=56.), 50.) > 30.
  x, velocity, yaw_rate = model
  assert run_left((x, [0.5] * 6 + velocity[6:], yaw_rate)) == wide  # crawling start of a launch


@pytest.mark.parametrize("model, distance", [
  (path(speed=6., radius=-20., heading=90.), 40.), (path(speed=6., radius=50., heading=60.), 40.),
  (path(speed=6., radius=-50., heading=15.), 40.), (path(speed=6., radius=-50., heading=60.), 61.),
  (path(speed=6., radius=-50., heading=60.), 0.), (([], [], []), 40.), (None, 40.),
  ((path()[0], [math.nan] * 33, path()[2]), 40.),
])
def test_other_plain_left_turns_keep_the_configured_speed(model, distance):
  assert run_left(model, distance) == 0.


@pytest.mark.parametrize("model, distance", [
  (path(speed=3., radius=-50., heading=30.), 57.),  # only 30 m in sight
  (path(speed=4., radius=-50., heading=60.), 42.),  # still bending at the end, 2 m short
  (path(speed=10., radius=-45., heading=26.), 50.),  # straight for 30 m before the junction
  (path(speed=10., radius=-45., heading=52.), 50.),  # less than 10 degrees after the window boundary
])
def test_a_plain_left_needs_the_path_to_reach_and_bend_near_the_guided_point(model, distance):
  assert run_left(model, distance) == 0.
  turn, cue = GentleTurn(), (1, PLAIN_LEFT_DISPLAY_TYPE)
  wide = path(speed=8., radius=-50., heading=90.)
  for i in range(21):
    speed = turn.update(i * 0.05, cue, distance, wide)
  assert speed > 30.
  assert turn.update(1.05, cue, distance, model) == 0.


def test_a_tight_crawl_or_a_bend_behind_the_guided_turn_is_not_a_wide_turn():
  x, velocity, _ = path(speed=6.)
  crawl = x, [6.] + [1.5] * 11 + velocity[12:], [0.] + [-0.4] * 11 + [0.] * 21
  assert run_left(crawl) == 0.
  x, velocity, _ = path(speed=8.)
  assert run_left((x, velocity, [-8. / 60. if s < 30. else 8. / 60. if s < 58. else 0. for s in x])) == 0.  # S-bend
  x, velocity, _ = path(speed=12.)
  late = x, velocity, [-0.17 if s > 72. else 0. for s in x]
  assert run_left(late, 30.) == 0.
  assert run_left(late, 60.) == 40.


@pytest.mark.parametrize("model, distance", [
  (path(speed=6., radius=-20., heading=60.), 40.), (path(speed=6., radius=-10., heading=14.), 40.),
  (path(speed=6., radius=-50., heading=60.), 56.),
])
def test_a_tight_path_or_the_next_turn_ends_the_wide_left_turn_at_once(model, distance):
  turn, cue = GentleTurn(), (1, PLAIN_LEFT_DISPLAY_TYPE)
  speeds = [turn.update(i * 0.05, cue, 40., path(speed=6., radius=-50., heading=60.)) for i in range(25)]
  speeds += [turn.update(i * 0.05, cue, distance, model) for i in range(25, 30)]
  assert speeds[24] > 30. and not any(speeds[25:])
