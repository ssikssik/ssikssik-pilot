"""Exercise input recovery through SsikssikPlanner and the native MPC solver."""
import math

import pytest

from openpilot.selfdrive.controls.lib.longitudinal_planner import NavigationLeadHistory
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import simulation_params
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant


@pytest.mark.parametrize("e2e", [False, True])
def test_force_decel_overrides_positive_cruise_and_recovers(e2e):
  with simulation_params():
    plant = Plant(speed=15., e2e=e2e)
    for _ in range(25):
      plant.step(v_cruise=25.)
    assert plant.acceleration > 0.
    initial = plant.speed
    plant.force_decel = True
    for _ in range(40):
      plant.step(v_cruise=25.)
      assert plant.acceleration <= 0.
      assert plant.planner.output_v_target_now <= plant.sm['carState'].vEgo
      assert plant.planner.mpc.solution_status == 0
    assert plant.speed < initial - .5
    plant.force_decel = False
    for _ in range(100):
      plant.step(v_cruise=25.)
    assert plant.acceleration > 0.


@pytest.mark.parametrize("bad_speed,ratio", [
  (math.nan, 1.), (math.inf, 1.), (-math.inf, 1.), (-5., 1.),
  (25., math.nan), (25., math.inf), (25., -math.inf),
])
def test_invalid_cruise_never_poison_solver_or_request_propulsion(bad_speed, ratio):
  with simulation_params():
    plant = Plant(speed=15.)
    for _ in range(20):
      plant.step(v_cruise=25.)
    assert plant.acceleration > 0.
    for i in range(25):
      plant.step(v_cruise=bad_speed if not i else 25., cluster_ratio=ratio if not i else 1.)
      assert all(math.isfinite(x) for x in (plant.acceleration, plant.planner.output_v_target_now,
                                            plant.planner.v_cruise_kph, plant.driving.v_cruise))
      assert plant.planner.mpc.solution_status == 0
      assert not plant.driving._paddle_stop
      if not i:
        assert plant.acceleration <= 0.
        assert plant.planner.output_v_target_now <= plant.sm['carState'].vEgo
    assert plant.acceleration > 0.


def test_navigation_cost_counts_only_distinct_radar_selections():
  history = NavigationLeadHistory()
  ids = (7, -1)
  for stamp, expected in [(50, 1), (50, 1), (100, 2), (100, 2), (250, 3), (401, 1)]:
    history.observe(stamp * 1_000_000, ids, True)
    assert history.count == expected
  for offset, other, valid in [(0, (8, -1), True), (10, (7, 7), True), (-10, ids, True), (20, ids, False)]:
    history.observe(history.stamp + offset * 1_000_000, other, valid)
    assert history.count == 0
    history.observe(history.stamp + 50_000_000, ids, True)
    assert history.count == 1
  history.observe(history.stamp + 50_000_000, (8, -1), True)
  assert history.count == 1
  history.observe(history.stamp + 50_000_000, (-1, -1), True)
  assert history.count == 0


@pytest.mark.parametrize("failures", [1, 25])
@pytest.mark.parametrize("measured", [-.7, .7])
def test_solver_recovery_uses_fresh_motion_without_carrying_positive_accel(monkeypatch, failures, measured):
  with simulation_params():
    plant = Plant(speed=28.)
    mpc = plant.planner.mpc
    solve = mpc.run

    def inject():
      if failed:
        mpc.params[0, 2] = math.nan
      solve()

    monkeypatch.setattr(mpc, 'run', inject)
    for i in range(-18, failures + 1):
      # Hold the measured trajectory fixed even while the solver reports failure.
      failed = 0 <= i < failures
      plant.speed = 28. + i * .05 * measured
      plant.acceleration = measured
      plant.step(v_cruise=26.)
      assert mpc.solution_status == int(failed)
    assert mpc.x0[1] == pytest.approx(plant.sm['carState'].vEgo)
    assert mpc.x0[2] == pytest.approx(min(measured, 0.))
    assert plant.planner.output_v_target_now <= plant.sm['carState'].vEgo + .001
    if measured < 0.:
      assert plant.planner.output_a_target < -.5


def test_invalid_speed_cannot_request_additional_navigation_cost(monkeypatch):
  with simulation_params():
    plant = Plant(speed=15.)
    update = plant.driving.update
    solve = plant.planner.mpc.update
    calls = []

    def navigation(*args, **kwargs):
      speed = update(*args, **kwargs)
      plant.driving.navi_decel_active = True
      return speed

    def record(*args, **kwargs):
      calls.append(bool(kwargs['navi_boundary_allowed']))
      return solve(*args, **kwargs)

    monkeypatch.setattr(plant.driving, 'update', navigation)
    monkeypatch.setattr(plant.planner.mpc, 'update', record)
    # Isolate the speed gate from the separate selection-history checks.
    monkeypatch.setattr(plant.planner.navi_history, 'observe', lambda *args: None)
    plant.planner.navi_history.count = 3
    monkeypatch.setattr(plant.sm, 'all_checks', lambda *args, **kwargs: True)
    for speed, ratio in [(12., 1.), (math.nan, 1.), (-1., 1.), (12., math.nan), (12., math.inf), (12., 1.)]:
      plant.step(v_cruise=speed, cluster_ratio=ratio)
    assert calls == [True, False, False, False, False, True]


@pytest.mark.parametrize("force,cruise", [(True, 25.), (False, math.nan)])
def test_standstill_override_does_not_launch(force, cruise):
  with simulation_params():
    plant = Plant(speed=0., force_decel=force)
    for _ in range(20):
      plant.step(v_cruise=cruise)
      assert plant.should_stop
      assert plant.speed == 0.
      assert plant.planner.mpc.solution_status == 0
